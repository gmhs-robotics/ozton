//! Shared GPUI form layout for the hardware, simulation and analysis inspectors.
use std::{
    collections::{HashMap, HashSet},
    hash::{Hash, Hasher},
    panic::Location,
};

use gpui::{prelude::*, *};
use gpui_component::{checkbox::Checkbox, Disableable as _};

use super::Button;
use crate::{
    shell::{commands::Command, Hub},
    theme::{ui_px, Palette},
};
mod diagram;
mod game_view;
mod inputs;
mod layout;
mod media;
mod slider;
pub(crate) mod units;

#[derive(Default)]
pub(crate) struct Fields {
    game: game_view::GameView,
    pub(crate) list_drop: Option<(u64, String, String)>,
    pub action: Option<u64>,
    pub changed: bool,
    pub(crate) held: Option<u64>,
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
        self.list_drop = None;
        self.diagram_press = None;
        self.inputs.retain(|key, _| self.used.contains(key));
        self.sliders.retain(|key, _| self.used.contains(key));
        self.used.clear();
    }
}

pub(crate) struct Form<'a, 'b> {
    pub p: Palette,
    pub window: &'a mut Window,
    pub(crate) cx: &'a mut Context<'b, Hub>,
    fields: &'a mut Fields,
    nodes: Vec<AnyElement>,
    breaks: Vec<usize>,
    scope: u64,
    indices: HashMap<u64, usize>,
    enabled: bool,
}
impl<'a, 'b> Form<'a, 'b> {
    pub(crate) fn new(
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
    pub(crate) fn list_id(&self, key: impl Hash) -> u64 {
        hash((self.scope, key))
    }
    pub(crate) fn take_drop(&mut self, id: u64) -> Option<(String, String)> {
        if self.fields.list_drop.as_ref()?.0 != id {
            return None;
        }
        let (_, from, to) = self.fields.list_drop.take()?;
        Some((from, to))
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
        self.button_control(true, Button::Primary, label.to_string())
    }
    #[track_caller]
    pub fn destructive(&mut self, label: &str) -> bool {
        self.button_control(true, Button::Destructive, label.to_owned())
    }
    #[track_caller]
    pub fn enabled_action(&mut self, enabled: bool, label: impl ToString) -> bool {
        self.action(enabled, false, label)
    }
    #[track_caller]
    pub fn action(&mut self, enabled: bool, active: bool, label: impl ToString) -> bool {
        self.button_control(
            enabled,
            if active {
                Button::Selected
            } else {
                Button::Secondary
            },
            label.to_string(),
        )
    }

    #[track_caller]
    fn button_control(&mut self, enabled: bool, kind: Button, label: String) -> bool {
        let key = self.key(&label);
        let enabled = enabled && self.enabled;
        let node = kind
            .component(("action", key), enabled, self.p)
            .max_w_full()
            .label(label)
            .on_click(
                self.cx
                    .listener(move |hub, event: &ClickEvent, window, cx| {
                        if matches!(event, ClickEvent::Mouse(_)) {
                            hub.focus.focus(window, cx);
                        }
                        hub.fields.action = Some(key);
                        cx.notify();
                    }),
            );
        self.push(node);
        self.consume_action(key, enabled)
    }

    #[track_caller]
    pub(crate) fn command_button(
        &mut self,
        enabled: bool,
        active: bool,
        label: impl ToString,
        command: Command,
    ) {
        let kind = if active {
            Button::Selected
        } else {
            Button::Secondary
        };
        self.command_button_kind(enabled, kind, label, command);
    }

    #[track_caller]
    pub(crate) fn command_button_kind(
        &mut self,
        enabled: bool,
        kind: Button,
        label: impl ToString,
        command: Command,
    ) {
        let label = label.to_string();
        let key = self.key(&label);
        let enabled = enabled && self.enabled;
        let recording = match &command {
            Command::LoadRecording(path)
            | Command::CopyRecordingLink(path)
            | Command::CopyRecordingPath(path)
            | Command::RevealRecording(path)
            | Command::SaveRecordingCopy(path) => Some(path.clone()),
            _ => None,
        };
        let node = kind
            .component(("action", key), enabled, self.p)
            .when_some(recording, |button, path| {
                button.on_mouse_down(
                    MouseButton::Right,
                    self.cx.listener(move |hub, event: &MouseDownEvent, w, cx| {
                        cx.stop_propagation();
                        hub.open_recording_menu(&path, event.position, w, cx);
                    }),
                )
            })
            .max_w_full()
            .label(label)
            .on_click(self.command_listener(command));
        self.push(node);
    }

    fn command_listener(
        &self,
        command: Command,
    ) -> impl Fn(&ClickEvent, &mut Window, &mut App) + 'static {
        let owner = self.cx.weak_entity();
        move |event, window, cx| {
            owner
                .update(cx, |hub, cx| {
                    if matches!(event, ClickEvent::Mouse(_)) {
                        hub.focus.focus(window, cx);
                    }
                    if hub.dispatch(command.clone(), window, cx) {
                        hub.fields.changed = true;
                    }
                })
                .ok();
        }
    }

    /// Bind a custom control to this form's focus, enabled state and scoped action queue.
    #[track_caller]
    pub(crate) fn custom_action(
        &mut self,
        id: impl Hash,
        build: impl FnOnce(ElementId, bool) -> Stateful<Div>,
    ) -> bool {
        let key = self.key(id);
        let node = build(("custom", key).into(), self.enabled);
        self.press(key, self.enabled, node)
    }

    #[track_caller]
    pub(crate) fn button_action(
        &mut self,
        id: impl Hash,
        build: impl FnOnce(ElementId, bool) -> gpui_component::button::Button,
    ) -> bool {
        let key = self.key(id);
        let enabled = self.enabled;
        let node = build(("custom", key).into(), enabled).on_click(self.cx.listener(
            move |hub, event: &ClickEvent, window, cx| {
                if matches!(event, ClickEvent::Mouse(_)) {
                    hub.focus.focus(window, cx);
                }
                hub.fields.action = Some(key);
                cx.notify();
            },
        ));
        self.push(node);
        self.consume_action(key, enabled)
    }

    fn press(&mut self, key: u64, enabled: bool, node: Stateful<Div>) -> bool {
        let node = node.when(enabled, |el| {
            el.on_click(
                self.cx
                    .listener(move |hub, event: &ClickEvent, window, cx| {
                        if matches!(event, ClickEvent::Mouse(_)) {
                            hub.focus.focus(window, cx);
                        }
                        hub.fields.action = Some(key);
                        cx.notify();
                    }),
            )
        });
        self.push(node);
        self.consume_action(key, enabled)
    }

    fn consume_action(&mut self, key: u64, enabled: bool) -> bool {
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
        let label = label.to_string();
        let key = self.key(&label);
        let node = Checkbox::new(("action", key))
            .checked(*value)
            .disabled(!self.enabled)
            .label(label)
            .on_change(self.cx.listener(move |hub, _, _, cx| {
                hub.fields.action = Some(key);
                cx.notify();
            }));
        self.push(node);
        if self.consume_action(key, self.enabled) {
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
