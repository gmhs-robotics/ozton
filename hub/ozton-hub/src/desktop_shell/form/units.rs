//! Reusable dimensioned number and unit-switching input components.
mod vectors;

use std::ops::RangeInclusive;

use gpui_component::{input::Input, tooltip::Tooltip};
use ozton_robot::{Angle, Length};

use super::*;

pub trait UnitChoice: Copy + Eq + 'static {
    const ALL: &'static [Self];
    fn label(self) -> &'static str;
    fn index(self) -> usize;
    fn from_index(index: usize) -> Self;
    fn to_base(self, value: f64) -> f64;
    fn display_value(self, base: f64) -> f64;
    fn parse_suffix(suffix: &str) -> Option<Self>;

    fn next(self) -> Self {
        Self::from_index((self.index() + 1) % Self::ALL.len())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LengthUnit {
    In,
    Mm,
    Cm,
    M,
    Ft,
}

impl LengthUnit {
    pub fn from_length(v: Length) -> (Self, f64) {
        match v {
            Length::In(x) => (Self::In, x),
            Length::Mm(x) => (Self::Mm, x),
            Length::Cm(x) => (Self::Cm, x),
            Length::M(x) => (Self::M, x),
            Length::Ft(x) => (Self::Ft, x),
        }
    }

    pub fn to_length(self, value: f64) -> Length {
        match self {
            Self::In => Length::In(value),
            Self::Mm => Length::Mm(value),
            Self::Cm => Length::Cm(value),
            Self::M => Length::M(value),
            Self::Ft => Length::Ft(value),
        }
    }
}

impl UnitChoice for LengthUnit {
    const ALL: &'static [Self] = &[Self::In, Self::Mm, Self::Cm, Self::M, Self::Ft];

    fn label(self) -> &'static str {
        match self {
            Self::In => "in",
            Self::Mm => "mm",
            Self::Cm => "cm",
            Self::M => "m",
            Self::Ft => "ft",
        }
    }

    fn index(self) -> usize {
        self as usize
    }

    fn from_index(index: usize) -> Self {
        Self::ALL[index % Self::ALL.len()]
    }

    fn to_base(self, value: f64) -> f64 {
        self.to_length(value).metres()
    }

    fn display_value(self, metres: f64) -> f64 {
        match self {
            Self::In => metres / 0.0254,
            Self::Mm => metres / 0.001,
            Self::Cm => metres / 0.01,
            Self::M => metres,
            Self::Ft => metres / 0.3048,
        }
    }

    fn parse_suffix(suffix: &str) -> Option<Self> {
        match suffix.trim().to_ascii_lowercase().as_str() {
            "in" | "\"" | "inch" | "inches" => Some(Self::In),
            "mm" => Some(Self::Mm),
            "cm" => Some(Self::Cm),
            "m" | "meter" | "meters" | "metre" | "metres" => Some(Self::M),
            "ft" | "'" | "foot" | "feet" => Some(Self::Ft),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AngleUnit {
    Deg,
    Rad,
}

impl AngleUnit {
    pub fn from_angle(v: Angle) -> (Self, f64) {
        match v {
            Angle::Deg(x) => (Self::Deg, x),
            Angle::Rad(x) => (Self::Rad, x),
        }
    }

    pub fn to_angle(self, value: f64) -> Angle {
        match self {
            Self::Deg => Angle::Deg(value),
            Self::Rad => Angle::Rad(value),
        }
    }
}

impl UnitChoice for AngleUnit {
    const ALL: &'static [Self] = &[Self::Deg, Self::Rad];

    fn label(self) -> &'static str {
        match self {
            Self::Deg => "°",
            Self::Rad => "rad",
        }
    }

    fn index(self) -> usize {
        self as usize
    }

    fn from_index(index: usize) -> Self {
        Self::ALL[index % Self::ALL.len()]
    }

    fn to_base(self, value: f64) -> f64 {
        match self {
            Self::Deg => value.to_radians(),
            Self::Rad => value,
        }
    }

    fn display_value(self, rad: f64) -> f64 {
        match self {
            Self::Deg => rad.to_degrees(),
            Self::Rad => rad,
        }
    }

    fn parse_suffix(suffix: &str) -> Option<Self> {
        match suffix.trim().to_ascii_lowercase().as_str() {
            "°" | "deg" | "degree" | "degrees" => Some(Self::Deg),
            "rad" | "radian" | "radians" => Some(Self::Rad),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ForceUnit {
    N,
    Lbf,
}

impl UnitChoice for ForceUnit {
    const ALL: &'static [Self] = &[Self::N, Self::Lbf];

    fn label(self) -> &'static str {
        match self {
            Self::N => "N",
            Self::Lbf => "lbf",
        }
    }

    fn index(self) -> usize {
        self as usize
    }

    fn from_index(index: usize) -> Self {
        Self::ALL[index % Self::ALL.len()]
    }

    fn to_base(self, value: f64) -> f64 {
        match self {
            Self::N => value,
            Self::Lbf => value * 4.448_221_615_260_5,
        }
    }

    fn display_value(self, newtons: f64) -> f64 {
        match self {
            Self::N => newtons,
            Self::Lbf => newtons / 4.448_221_615_260_5,
        }
    }

    fn parse_suffix(suffix: &str) -> Option<Self> {
        match suffix.trim().to_ascii_lowercase().as_str() {
            "n" | "newton" | "newtons" => Some(Self::N),
            "lbf" | "lb" | "lbs" => Some(Self::Lbf),
            _ => None,
        }
    }
}

/// Format a floating-point dimension cleanly without noisy float tail artifacts.
pub(crate) fn format_dim(value: f64) -> String {
    if !value.is_finite() || value.abs() < 1e-9 {
        return "0".to_owned();
    }
    let rounded = (value * 1000.0).round() / 1000.0;
    let s = format!("{rounded:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".to_owned()
    } else {
        s.to_owned()
    }
}

/// Parse `"12.5"` or `"12.5 in"` into `(value, Option<Unit>)`.
pub(super) fn parse_numeric_with_optional_unit<U: UnitChoice>(
    raw: &str,
) -> Option<(f64, Option<U>)> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return None;
    }
    if let Ok(v) = trimmed.parse::<f64>() {
        return v.is_finite().then_some((v, None));
    }
    let idx = trimmed
        .find(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | '+' | 'e' | 'E')))?;
    let (num_str, unit_str) = trimmed.split_at(idx);
    let val = num_str.trim().parse::<f64>().ok()?;
    val.is_finite()
        .then_some((val, Some(U::parse_suffix(unit_str)?)))
}

impl Form<'_, '_> {
    pub(super) fn unit_badge<U: UnitChoice>(&mut self, key: u64, unit: U) -> (Stateful<Div>, bool) {
        let p = self.p;
        let enabled = self.enabled;
        let tip = format!(
            "Unit: {} (click to cycle: {})",
            unit.label(),
            U::ALL
                .iter()
                .map(|u| u.label())
                .collect::<Vec<_>>()
                .join(" · ")
        );
        let badge = div()
            .id(("unit-cycle", key))
            .flex_none()
            .h_full()
            .px_1p5()
            .flex()
            .items_center()
            .justify_center()
            .border_l_1()
            .border_color(p.border)
            .bg(p.panel)
            .font_family(crate::theme::mono_font())
            .text_size(px(10.))
            .font_weight(FontWeight::MEDIUM)
            .text_color(p.dim)
            .child(unit.label())
            .tooltip(move |w, cx| Tooltip::new(tip.clone()).build(w, cx))
            .when(enabled, |el| {
                el.cursor_pointer()
                    .hover(move |s| s.bg(p.raised).text_color(p.text))
                    .on_click(self.cx.listener(move |hub, _, window, cx| {
                        hub.focus.focus(window, cx);
                        hub.fields.action = Some(key);
                        cx.notify();
                    }))
            });
        let clicked = if enabled && self.fields.action == Some(key) {
            self.fields.action = None;
            self.fields.changed = true;
            true
        } else {
            false
        };
        (badge, clicked)
    }

    fn push_dimension_box(
        &mut self,
        label: &str,
        editor: Entity<gpui_component::input::InputState>,
        unit_badge: Stateful<Div>,
    ) {
        let p = self.p;
        let control = div()
            .flex()
            .items_center()
            .h(px(26.))
            .flex_1()
            .min_w(px(80.))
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
                    .text_size(px(12.))
                    .child(
                        Input::new(&editor)
                            .appearance(false)
                            .bordered(false)
                            .h(px(24.))
                            .disabled(!self.enabled),
                    ),
            )
            .child(unit_badge);

        if label.is_empty() {
            self.push(control);
        } else {
            self.push(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .gap_2()
                    .w_full()
                    .child(
                        div()
                            .text_size(px(12.))
                            .text_color(p.muted)
                            .flex_none()
                            .child(label.to_owned()),
                    )
                    .child(div().w(px(126.)).max_w_full().flex().child(control)),
            );
        }
    }

    /// Compact inline dimensioned input `[ value | unit ]` backed by a SI base `f64`.
    #[track_caller]
    pub fn quantity_unit<U: UnitChoice>(
        &mut self,
        label: &str,
        base_value: &mut f64,
        default_unit: U,
        limits_base: Option<RangeInclusive<f64>>,
    ) -> bool {
        let field_key = self.key(label);
        let unit_key = self.key(("unit", label));
        let unit_idx = *self
            .fields
            .unit_choices
            .entry(unit_key)
            .or_insert_with(|| default_unit.index());
        let mut unit = U::from_index(unit_idx);
        let (unit_badge, unit_clicked) = self.unit_badge(unit_key, unit);
        if unit_clicked {
            unit = unit.next();
            self.fields.unit_choices.insert(unit_key, unit.index());
            self.force_input_value(field_key, format_dim(unit.display_value(*base_value)));
        }

        let mut text = format_dim(unit.display_value(*base_value));
        let (edited, editor) = self.sync_input(field_key, &mut text, "");
        let previous = *base_value;
        if edited {
            if let Some((val, typed_unit)) = parse_numeric_with_optional_unit::<U>(&text) {
                if let Some(next_u) = typed_unit {
                    unit = next_u;
                    self.fields.unit_choices.insert(unit_key, unit.index());
                }
                let next_base = unit.to_base(val);
                if limits_base.as_ref().is_none_or(|r| r.contains(&next_base)) {
                    *base_value = next_base;
                }
            }
        }
        self.set_input_model(field_key, format_dim(unit.display_value(*base_value)));
        self.push_dimension_box(label, editor, unit_badge);
        (previous - *base_value).abs() > 1e-12
    }

    /// Compact inline dimensioned input for an `ozton_robot::Length` (preserves stored unit).
    #[track_caller]
    pub fn length_field(&mut self, label: &str, value: &mut Length) -> bool {
        let field_key = self.key(label);
        let unit_key = self.key(("len-unit", label));
        let (mut unit, mut num) = LengthUnit::from_length(*value);
        let (unit_badge, unit_clicked) = self.unit_badge(unit_key, unit);
        let mut changed = false;
        if unit_clicked {
            let metres = value.metres();
            unit = unit.next();
            num = unit.display_value(metres);
            *value = unit.to_length(num);
            self.force_input_value(field_key, format_dim(num));
            changed = true;
        }
        let mut text = format_dim(num);
        let (edited, editor) = self.sync_input(field_key, &mut text, "");
        if edited {
            if let Some((val, typed_unit)) = parse_numeric_with_optional_unit::<LengthUnit>(&text) {
                let next = typed_unit.unwrap_or(unit).to_length(val);
                if next != *value {
                    *value = next;
                    changed = true;
                }
            }
        }
        self.set_input_model(field_key, format_dim(LengthUnit::from_length(*value).1));
        self.push_dimension_box(label, editor, unit_badge);
        changed
    }

    /// Compact 2-column grid pair for two `Length` dimensions (e.g. Left/Right, Rear/Front).
    #[track_caller]
    pub fn length_pair(
        &mut self,
        left_label: &str,
        left_val: &mut Length,
        right_label: &str,
        right_val: &mut Length,
    ) -> bool {
        let mut changed = false;
        let p = self.p;
        let old = std::mem::take(&mut self.nodes);
        for (lbl, val) in [(left_label, left_val), (right_label, right_val)] {
            let cell_old = std::mem::take(&mut self.nodes);
            changed |= self.length_field("", val);
            let input_nodes = std::mem::replace(&mut self.nodes, cell_old);
            self.push(
                div()
                    .flex_1()
                    .min_w_0()
                    .flex()
                    .flex_col()
                    .gap_0p5()
                    .child(
                        div()
                            .text_size(px(11.))
                            .text_color(p.dim)
                            .child(lbl.to_owned()),
                    )
                    .children(input_nodes),
            );
        }
        let cells = std::mem::replace(&mut self.nodes, old);
        self.push(div().flex().w_full().gap_2().children(cells));
        changed
    }

    /// Compact inline dimensioned input for an `ozton_robot::Angle`.
    #[track_caller]
    pub fn angle_field(&mut self, label: &str, value: &mut Angle) -> bool {
        let field_key = self.key(label);
        let unit_key = self.key(("ang-unit", label));
        let (mut unit, mut num) = AngleUnit::from_angle(*value);
        let (unit_badge, unit_clicked) = self.unit_badge(unit_key, unit);
        let mut changed = false;
        if unit_clicked {
            let rad = value.radians();
            unit = unit.next();
            num = unit.display_value(rad);
            *value = unit.to_angle(num);
            self.force_input_value(field_key, format_dim(num));
            changed = true;
        }
        let mut text = format_dim(num);
        let (edited, editor) = self.sync_input(field_key, &mut text, "");
        if edited {
            if let Some((val, typed_unit)) = parse_numeric_with_optional_unit::<AngleUnit>(&text) {
                let next = typed_unit.unwrap_or(unit).to_angle(val);
                if next != *value {
                    *value = next;
                    changed = true;
                }
            }
        }
        self.set_input_model(field_key, format_dim(AngleUnit::from_angle(*value).1));
        self.push_dimension_box(label, editor, unit_badge);
        changed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[core::prelude::v1::test]
    fn parses_plain_and_unit_bearing_dimensions() {
        assert_eq!(
            parse_numeric_with_optional_unit::<LengthUnit>("12.5"),
            Some((12.5, None))
        );
        assert_eq!(
            parse_numeric_with_optional_unit::<LengthUnit>("12.5 in"),
            Some((12.5, Some(LengthUnit::In)))
        );
        assert_eq!(
            parse_numeric_with_optional_unit::<LengthUnit>("-250mm"),
            Some((-250.0, Some(LengthUnit::Mm)))
        );
        assert_eq!(
            parse_numeric_with_optional_unit::<AngleUnit>("90 deg"),
            Some((90.0, Some(AngleUnit::Deg)))
        );
        assert_eq!(format_dim(0.0), "0");
        assert_eq!(format_dim(-0.0), "0");
        assert_eq!(format_dim(7.6400001), "7.64");
    }
}
