//! Compact `(x, y, z)` coordinate vector input components.
use gpui::{div, prelude::*, px, Div, Entity, FontWeight, Rgba, Stateful};
use gpui_component::input::{Input, InputState};
use ozton_robot::Length;

use super::{format_dim, parse_numeric_with_optional_unit, LengthUnit, UnitChoice};
use crate::{desktop_shell::form::Form, theme::Palette};

fn axis_tint(index: usize, p: Palette) -> Rgba {
    match index {
        0 => p.red,
        1 => p.green,
        _ => p.blue,
    }
}

impl Form<'_, '_> {
    /// Unified `(X, Y, Z)` 3D coordinate input backed by `[Length; 3]`, sharing one unit pill.
    #[track_caller]
    pub fn vec3_length(&mut self, label: &str, values: &mut [Length; 3], axes: [&str; 3]) -> bool {
        let unit_key = self.key(("vec3-len-unit", label));
        let (mut unit, _) = LengthUnit::from_length(values[0]);
        let (unit_badge, unit_clicked) = self.unit_badge(unit_key, unit);
        let mut changed = false;
        let ids: [u64; 3] = [
            self.key((label, 0usize)),
            self.key((label, 1usize)),
            self.key((label, 2usize)),
        ];
        if unit_clicked {
            unit = unit.next();
            for (i, len) in values.iter_mut().enumerate() {
                let converted = unit.display_value(len.metres());
                *len = unit.to_length(converted);
                self.force_input_value(ids[i], format_dim(converted));
            }
            changed = true;
        }
        let mut editors = Vec::with_capacity(3);
        for (i, len) in values.iter_mut().enumerate() {
            let mut text = format_dim(unit.display_value(len.metres()));
            let (edited, editor) = self.sync_input(ids[i], &mut text, "0");
            if edited {
                if let Some((val, typed_unit)) =
                    parse_numeric_with_optional_unit::<LengthUnit>(&text)
                {
                    let next = typed_unit.unwrap_or(unit).to_length(val);
                    if (next.metres() - len.metres()).abs() > 1e-12 || next != *len {
                        *len = next;
                        changed = true;
                    }
                }
            }
            self.set_input_model(ids[i], format_dim(unit.display_value(len.metres())));
            editors.push(editor);
        }

        self.push_triple_bar(label, axes, editors, unit_badge);
        changed
    }

    /// Unified `(X, Y, Z)` 3D coordinate input backed by `[f64; 3]` in meters, sharing one unit pill.
    #[track_caller]
    pub fn vec3_meters(
        &mut self,
        label: &str,
        values_m: &mut [f64; 3],
        axes: [&str; 3],
        default_unit: LengthUnit,
    ) -> bool {
        let unit_key = self.key(("vec3-m-unit", label));
        let unit_idx = *self
            .fields
            .unit_choices
            .entry(unit_key)
            .or_insert_with(|| default_unit.index());
        let mut unit = LengthUnit::from_index(unit_idx);
        let (unit_badge, unit_clicked) = self.unit_badge(unit_key, unit);
        let ids: [u64; 3] = [
            self.key((label, 0usize)),
            self.key((label, 1usize)),
            self.key((label, 2usize)),
        ];
        if unit_clicked {
            unit = unit.next();
            self.fields.unit_choices.insert(unit_key, unit.index());
            for (i, &m) in values_m.iter().enumerate() {
                self.force_input_value(ids[i], format_dim(unit.display_value(m)));
            }
        }

        let mut changed = false;
        let mut editors = Vec::with_capacity(3);
        for (i, m) in values_m.iter_mut().enumerate() {
            let mut text = format_dim(unit.display_value(*m));
            let (edited, editor) = self.sync_input(ids[i], &mut text, "0");
            if edited {
                if let Some((val, typed_unit)) =
                    parse_numeric_with_optional_unit::<LengthUnit>(&text)
                {
                    if let Some(next_u) = typed_unit {
                        unit = next_u;
                        self.fields.unit_choices.insert(unit_key, unit.index());
                    }
                    let next_m = unit.to_base(val);
                    if (next_m - *m).abs() > 1e-12 {
                        *m = next_m;
                        changed = true;
                    }
                }
            }
            self.set_input_model(ids[i], format_dim(unit.display_value(*m)));
            editors.push(editor);
        }

        self.push_triple_bar(label, axes, editors, unit_badge);
        changed
    }

    fn push_triple_bar(
        &mut self,
        label: &str,
        axes: [&str; 3],
        editors: Vec<Entity<InputState>>,
        unit_badge: Stateful<Div>,
    ) {
        let p = self.p;
        let mut bar = div()
            .flex()
            .items_center()
            .h(px(26.))
            .w_full()
            .rounded_md()
            .border_1()
            .border_color(p.border)
            .bg(p.bg)
            .overflow_hidden();

        for (i, (axis, editor)) in axes.into_iter().zip(editors).enumerate() {
            let tint = axis_tint(i, p);
            bar = bar.child(
                div()
                    .flex_1()
                    .min_w_0()
                    .h_full()
                    .flex()
                    .items_center()
                    .when(i > 0, |el| el.border_l_1().border_color(p.border))
                    .child(
                        div()
                            .pl_1p5()
                            .pr_0p5()
                            .font_family(crate::theme::mono_font())
                            .text_size(px(10.))
                            .font_weight(FontWeight::BOLD)
                            .text_color(tint)
                            .child(axis.to_owned()),
                    )
                    .child(
                        div()
                            .flex_1()
                            .min_w_0()
                            .font_family(crate::theme::mono_font())
                            .text_size(px(11.))
                            .child(
                                Input::new(&editor)
                                    .appearance(false)
                                    .bordered(false)
                                    .h(px(24.))
                                    .disabled(!self.enabled),
                            ),
                    ),
            );
        }
        bar = bar.child(unit_badge);

        if label.is_empty() {
            self.push(bar);
        } else {
            self.push(
                div()
                    .flex()
                    .flex_col()
                    .gap_1()
                    .w_full()
                    .child(
                        div()
                            .text_size(px(11.))
                            .text_color(p.dim)
                            .child(label.to_owned()),
                    )
                    .child(bar),
            );
        }
    }
}
