//! Shared GPUI form layout for the hardware, simulation and analysis inspectors.
use std::{
    collections::{HashMap, HashSet},
    hash::{Hash, Hasher},
    panic::Location,
};

use gpui::{prelude::*, *};

use super::Hub;
use crate::theme::{ui_px, Palette};
mod diagram;
mod inputs;
mod layout;
mod media;
mod slider;
pub(crate) mod units;

#[derive(Default)]
pub(super) struct Fields {
    pub action: Option<u64>,
    pub changed: bool,
    pub(super) held: Option<u64>,
    diagram_press: Option<(u64, Point<Pixels>)>,
    pads: HashMap<u64, Bounds<Pixels>>,
    expanded: HashMap<u64, bool>,
    unit_choices: HashMap<u64, usize>,
    inputs: HashMap<u64, inputs::Field>,
    sliders: HashMap<u64, slider::StepSlider>,
    used: HashSet<u64>,
}
impl Fields {
    pub fn finish(&mut self) {
        self.action = None;
        self.diagram_press = None;
        self.inputs.retain(|key, _| self.used.contains(key));
        self.sliders.retain(|key, _| self.used.contains(key));
        self.used.clear();
    }
}

pub(crate) struct Form<'a, 'b> {
    pub p: Palette,
    pub window: &'a mut Window,
    pub(super) cx: &'a mut Context<'b, Hub>,
    fields: &'a mut Fields,
    nodes: Vec<AnyElement>,
    breaks: Vec<usize>,
    scope: u64,
    indices: HashMap<u64, usize>,
    enabled: bool,
}
impl<'a, 'b> Form<'a, 'b> {
    pub(super) fn new(
        id: impl Hash,
        p: Palette,
        hub: &'a mut Fields,
        window: &'a mut Window,
        cx: &'a mut Context<'b, Hub>,
    ) -> Self {
        Self {
            p,
            fields: hub,
            window,
            cx,
            nodes: vec![],
            breaks: vec![],
            scope: hash(id),
            indices: HashMap::new(),
            enabled: true,
        }
    }
    #[track_caller]
    fn key(&mut self, item: impl Hash) -> u64 {
        let group = hash((self.scope, Location::caller(), item));
        let n = self.indices.entry(group).or_default();
        *n += 1;
        hash((group, *n))
    }
    pub fn push(&mut self, node: impl IntoElement) {
        self.nodes.push(node.into_any_element());
    }
    pub fn finish(self) -> Div {
        column().children(self.nodes)
    }
    pub fn label(&mut self, label: impl ToString) {
        self.colored_label(self.p.text, label)
    }
    pub fn colored_label(&mut self, color: Rgba, label: impl ToString) {
        self.push(div().min_w_0().text_color(color).child(label.to_string()))
    }
    pub fn weak(&mut self, label: impl ToString) {
        self.colored_label(self.p.dim, label)
    }
    pub fn monospace(&mut self, label: impl ToString) {
        self.push(
            div()
                .min_w_0()
                .font_family(crate::theme::mono_font())
                .child(label.to_string()),
        )
    }
    pub fn strong(&mut self, label: impl ToString) {
        self.push(
            div()
                .font_weight(FontWeight::SEMIBOLD)
                .child(label.to_string()),
        )
    }
    pub fn heading(&mut self, label: impl ToString) {
        self.push(
            div()
                .pt_1()
                .text_size(ui_px(16.))
                .font_weight(FontWeight::SEMIBOLD)
                .child(label.to_string()),
        )
    }
    pub fn separator(&mut self) {
        self.push(div().bg(self.p.border).h_px().w_full().my_1())
    }
    #[track_caller]
    pub fn button(&mut self, label: impl ToString) -> bool {
        self.action(true, false, label)
    }
    #[track_caller]
    pub fn primary(&mut self, label: impl ToString) -> bool {
        self.action(true, true, label)
    }
    #[track_caller]
    pub fn destructive(&mut self, label: &str) -> bool {
        let saved = self.p;
        self.p.accent = saved.danger;
        self.p.on_action = saved.on_danger;
        self.p.outline = saved.danger_pressed;
        let clicked = self.action(true, true, label);
        self.p = saved;
        clicked
    }
    #[track_caller]
    pub fn enabled_action(&mut self, enabled: bool, label: impl ToString) -> bool {
        self.action(enabled, false, label)
    }
    #[track_caller]
    pub fn action(&mut self, enabled: bool, active: bool, label: impl ToString) -> bool {
        self.control(enabled, active, label.to_string(), false)
    }

    #[track_caller]
    fn control(&mut self, enabled: bool, active: bool, label: String, toggle: bool) -> bool {
        let key = self.key(&label);
        let enabled = enabled && self.enabled;
        let p = self.p;
        let node = div()
            .id(("action", key))
            .flex_none()
            .when_else(
                toggle,
                |el| {
                    el.flex()
                        .items_center()
                        .gap_2()
                        .py_1()
                        .rounded_md()
                        .child(
                            div()
                                .size(ui_px(16.))
                                .flex_none()
                                .rounded_sm()
                                .border_1()
                                .flex()
                                .items_center()
                                .justify_center()
                                .border_color(if active { p.accent } else { p.outline })
                                .bg(if active { p.accent } else { p.bg })
                                .when(active, |el| {
                                    el.child(super::icons::icon_sized("check", p.on_action, 13.))
                                }),
                        )
                        .child(div().min_w_0().child(label.clone()))
                },
                |el| {
                    el.px_2()
                        .py_1()
                        .rounded_md()
                        .border_1()
                        .bg(if active { p.accent } else { p.raised })
                        .border_color(if active { p.accent } else { p.border })
                        .text_color(if active { p.on_action } else { p.text })
                        .font_weight(FontWeight::MEDIUM)
                        .child(label.clone())
                },
            )
            .when(!enabled, |el| el.opacity(0.46))
            .when(enabled, |el| {
                el.cursor_pointer()
                    .hover(move |s| {
                        if toggle {
                            s.bg(p.raised)
                        } else {
                            s.border_color(p.outline)
                        }
                    })
                    .on_click(self.cx.listener(move |hub, _, window, cx| {
                        hub.focus.focus(window, cx);
                        hub.fields.action = Some(key);
                        cx.notify();
                    }))
            });
        self.push(node);
        if enabled && self.fields.action == Some(key) {
            self.fields.action = None;
            self.fields.changed = true;
            true
        } else {
            false
        }
    }
    #[track_caller]
    pub fn choice<T: PartialEq>(&mut self, value: &mut T, option: T, label: impl ToString) -> bool {
        if self.action(true, *value == option, label) && *value != option {
            *value = option;
            true
        } else {
            false
        }
    }
    #[track_caller]
    pub fn toggle(&mut self, value: &mut bool, label: impl ToString) -> bool {
        if self.control(true, *value, label.to_string(), true) {
            *value = !*value;
            true
        } else {
            false
        }
    }
}
fn hash(key: impl Hash) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    key.hash(&mut h);
    h.finish()
}
pub(super) fn column() -> Div {
    div()
        .flex()
        .flex_col()
        .min_w_0()
        .gap_2()
        .w_full()
        .flex_none()
}
