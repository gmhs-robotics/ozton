//! Compact `(x, y, z)` and `(x, y, θ)` coordinate vector input components.
use gpui::{Div, Entity, FontWeight, Rgba, Stateful, div, prelude::*, px};
use gpui_component::input::{Input, InputState};
use ozton_robot::Length;

use super::{AngleUnit, LengthUnit, UnitChoice, format_dim, parse_numeric_with_optional_unit};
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
                let converted = unit.from_base(len.metres());
                *len = unit.to_length(converted);
                self.force_input_value(ids[i], format_dim(converted));
            }
            changed = true;
        }
        let mut editors = Vec::with_capacity(3);
        for (i, len) in values.iter_mut().enumerate() {
            let mut text = format_dim(unit.from_base(len.metres()));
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
            self.set_input_model(ids[i], format_dim(unit.from_base(len.metres())));
            editors.push(editor);
        }

        self.push_triple_bar(label, axes, [0, 1, 2], editors, unit_badge);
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
                self.force_input_value(ids[i], format_dim(unit.from_base(m)));
            }
        }

        let mut changed = false;
        let mut editors = Vec::with_capacity(3);
        for (i, m) in values_m.iter_mut().enumerate() {
            let mut text = format_dim(unit.from_base(*m));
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
            self.set_input_model(ids[i], format_dim(unit.from_base(*m)));
            editors.push(editor);
        }

        self.push_triple_bar(label, axes, [0, 1, 2], editors, unit_badge);
        changed
    }

    /// Unified `(X, Y, θ)` 2D pose coordinate input backed by `(x_m, y_m, heading_rad)`.
    #[track_caller]
    pub fn pose2d_field(
        &mut self,
        label: &str,
        x_m: &mut f64,
        y_m: &mut f64,
        heading_rad: &mut f64,
        default_unit: LengthUnit,
    ) -> bool {
        let len_key = self.key(("pose2d-len-unit", label));
        let unit_idx = *self
            .fields
            .unit_choices
            .entry(len_key)
            .or_insert_with(|| default_unit.index());
        let mut unit = LengthUnit::from_index(unit_idx);
        let (unit_badge, unit_clicked) = self.unit_badge(len_key, unit);
        let ids = [
            self.key((label, "x")),
            self.key((label, "y")),
            self.key((label, "h")),
        ];
        if unit_clicked {
            unit = unit.next();
            self.fields.unit_choices.insert(len_key, unit.index());
            self.force_input_value(ids[0], format_dim(unit.from_base(*x_m)));
            self.force_input_value(ids[1], format_dim(unit.from_base(*y_m)));
        }

        let mut changed = false;
        let mut editors = Vec::with_capacity(3);
        for (i, val_m) in [x_m, y_m].into_iter().enumerate() {
            let mut text = format_dim(unit.from_base(*val_m));
            let (edited, editor) = self.sync_input(ids[i], &mut text, "0");
            if edited {
                if let Some((val, typed_unit)) =
                    parse_numeric_with_optional_unit::<LengthUnit>(&text)
                {
                    if let Some(next_u) = typed_unit {
                        unit = next_u;
                        self.fields.unit_choices.insert(len_key, unit.index());
                    }
                    let next_m = unit.to_base(val).clamp(-2.0, 2.0);
                    if (next_m - *val_m).abs() > 1e-12 {
                        *val_m = next_m;
                        changed = true;
                    }
                }
            }
            self.set_input_model(ids[i], format_dim(unit.from_base(*val_m)));
            editors.push(editor);
        }
        let mut h_text = format_dim(heading_rad.to_degrees());
        let (h_edited, h_editor) = self.sync_input(ids[2], &mut h_text, "0");
        if h_edited {
            if let Some((val, typed_unit)) = parse_numeric_with_optional_unit::<AngleUnit>(&h_text)
            {
                let next_rad = typed_unit.unwrap_or(AngleUnit::Deg).to_base(val);
                if (next_rad - *heading_rad).abs() > 1e-12 {
                    *heading_rad = next_rad;
                    changed = true;
                }
            }
        }
        self.set_input_model(ids[2], format_dim(heading_rad.to_degrees()));
        editors.push(h_editor);

        self.push_triple_bar(label, ["X", "Y", "°"], [0, 1, 3], editors, unit_badge);
        changed
    }

    fn push_triple_bar(
        &mut self,
        label: &str,
        axes: [&str; 3],
        tint_slots: [usize; 3],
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

        for (i, ((axis, slot), editor)) in axes.into_iter().zip(tint_slots).zip(editors).enumerate()
        {
            let tint = if slot == 3 {
                p.accent
            } else {
                axis_tint(slot, p)
            };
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
