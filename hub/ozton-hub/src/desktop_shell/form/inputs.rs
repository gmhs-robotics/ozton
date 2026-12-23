use gpui_component::input::{Input, InputState};

use super::*;

pub(super) struct Field {
    editor: Entity<InputState>,
    model: String,
    observed: String,
}

impl Form<'_, '_> {
    #[track_caller]
    pub fn text(&mut self, value: &mut String, hint: &str) -> bool {
        let id = self.key(hint);
        self.edit(id, value, hint, false)
    }
    #[track_caller]
    pub fn search(&mut self, value: &mut String, hint: &str) {
        let id = self.key(hint);
        let new = !self.fields.inputs.contains_key(&id);
        self.edit(id, value, hint, false);
        if new {
            self.fields.inputs[&id]
                .editor
                .focus_handle(self.cx)
                .focus(self.window, self.cx);
        }
    }
    fn edit(&mut self, id: u64, value: &mut String, hint: &str, numeric: bool) -> bool {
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
        self.push(
            div()
                .w(px(if numeric { 86. } else { 240. }))
                .max_w_full()
                .when(numeric, |el| el.font_family(crate::theme::mono_font()))
                .child(Input::new(&editor).disabled(!self.enabled)),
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
        let edited = self.edit(id, &mut text, "", true);
        if !unit.trim().is_empty() {
            self.weak(unit.trim())
        }
        let valid = text.parse::<f64>().is_ok_and(f64::is_finite);
        let previous = *value;
        if edited && valid {
            if let Ok(v) = text.parse::<T>() {
                if limits.is_none_or(|range| range.contains(&v)) {
                    *value = v;
                }
            }
        }
        // Keep partial numeric input (including a minus sign or trailing dot)
        // while focused. Only commit finite, in-range values to the model.
        self.fields.inputs.get_mut(&id).unwrap().model = value.to_string();
        previous != *value
    }
}
