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
mod game_view {
    //! A second camera on the active simulation. The game supplies its camera and
    //! hit targets. Geometry, transforms and live samples come from the Field tab.
    use super::*;
    use crate::{render3d::Camera3D, workspaces::field::field_preview::FieldPreview};

    const TARGET: u64 = u64::MAX - 2; // The other two preview targets belong to Behaviors.

    #[derive(Default)]
    pub(super) struct GameView {
        request: Option<(u64, Camera3D)>,
        scope: Option<u64>,
        preview: FieldPreview,
    }

    impl Form<'_, '_> {
        pub(crate) fn game_view(&mut self, camera: Camera3D) -> Option<Div> {
            let view = &mut self.fields.game;
            view.request = Some((self.scope, camera));
            if view.scope != Some(self.scope) {
                return None;
            }
            view.preview.viewport.poll(self.cx);
            if let Some(error) = view.preview.viewport.error.clone() {
                self.weak(error);
                return None;
            }
            let image = view.preview.viewport.image.as_ref()?;
            Some(div().absolute().inset_0().child(image.element()))
        }
    }

    impl Hub {
        pub(crate) fn sync_game_view(&mut self, p: Palette, cx: &mut Context<Self>) {
            let view = &mut self.fields.game;
            let request = view.request.take();
            let scope = request.as_ref().map(|(id, _)| *id);
            if view.scope != scope {
                view.preview.clear(TARGET, &self.scenes, cx);
                *view = GameView {
                    scope,
                    ..Default::default()
                };
            }
            let Some((_, camera)) = request else {
                return;
            };
            let Some(tab) = self
                .model
                .field
                .tabs
                .iter()
                .find(|tab| Some(tab.id) == self.model.field.active)
            else {
                return;
            };
            view.preview
                .update(tab, Some(camera), p, &mut self.scenes, TARGET);
        }
    }
}
mod inputs;
mod layout;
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

impl Form<'_, '_> {
    /// Coordinates are fractions of the canvas. Return the held pointer in the same space.
    #[track_caller]
    pub fn diagram(
        &mut self,
        view: &crate::render3d::Viewport,
        height: f32,
        paths: Vec<(Vec<[f32; 2]>, Rgba)>,
        labels: Vec<([f32; 2], String, Rgba)>,
    ) -> Option<[f32; 2]> {
        self.diagram_aspect(view, height, 1., paths, labels)
    }

    #[track_caller]
    pub fn diagram_aspect(
        &mut self,
        view: &crate::render3d::Viewport,
        height: f32,
        aspect: f32,
        paths: Vec<(Vec<[f32; 2]>, Rgba)>,
        labels: Vec<([f32; 2], String, Rgba)>,
    ) -> Option<[f32; 2]> {
        let key = self.key("diagram");
        let handle = self.cx.weak_entity();
        let p = self.p;
        let mut area = div()
            .id(("diagram", key))
            .relative()
            .overflow_hidden()
            .bg(p.deep)
            .w_full()
            .max_w(ui_px(height * aspect))
            .mx_auto()
            .aspect_ratio(aspect)
            .flex_none()
            .when_some(view.image.as_ref(), |area, image| {
                area.child(div().absolute().inset_0().child(image.element()))
            })
            .child(
                canvas(
                    move |bounds, _, cx| {
                        handle
                            .update(cx, |hub, _| {
                                hub.fields.pads.insert(key, bounds);
                            })
                            .ok();
                    },
                    move |bounds, _, window, _| {
                        for (points, color) in paths {
                            let mut path = PathBuilder::stroke(px(1.5));
                            for (i, [x, y]) in points.into_iter().enumerate() {
                                let pt = point(
                                    bounds.left() + bounds.size.width * x,
                                    bounds.top() + bounds.size.height * y,
                                );
                                if i == 0 {
                                    path.move_to(pt)
                                } else {
                                    path.line_to(pt)
                                }
                            }
                            if let Ok(line) = path.build() {
                                window.paint_path(line, color)
                            }
                        }
                    },
                )
                .absolute()
                .size_full(),
            );
        for ([x, y], title, color) in labels {
            area = area.child(
                div()
                    .absolute()
                    .left(relative(x))
                    .top(relative(y))
                    .px_1()
                    .bg(p.raised)
                    .border_1()
                    .border_color(color)
                    .text_color(p.text)
                    .text_size(ui_px(12.))
                    .child(title),
            );
        }
        if self.enabled {
            area = area
                .on_mouse_down(
                    MouseButton::Left,
                    self.cx
                        .listener(move |hub, event: &MouseDownEvent, window, cx| {
                            hub.focus.focus(window, cx);
                            hub.fields.diagram_press = Some((key, event.position));
                            hub.fields.held = Some(key);
                            cx.notify()
                        }),
                )
                .on_mouse_move(self.cx.listener(move |hub, _, _, cx| {
                    if hub.fields.held == Some(key) {
                        cx.notify()
                    }
                }));
        }
        self.push(area);
        if !self.enabled {
            return None;
        }
        let b = self.fields.pads.get(&key)?;
        let cursor = match self.fields.diagram_press {
            Some((id, pt)) if id == key => pt,
            _ if self.fields.held == Some(key) => self.window.mouse_position(),
            _ => return None,
        };
        let pos = cursor - b.origin;
        Some([
            (pos.x / b.size.width).clamp(0., 1.),
            (pos.y / b.size.height).clamp(0., 1.),
        ])
    }
}

impl Form<'_, '_> {
    pub fn progress(&mut self, value: f32) {
        self.push(
            div()
                .h(px(5.))
                .w_full()
                .bg(self.p.raised)
                .rounded_full()
                .overflow_hidden()
                .child(
                    div()
                        .h_full()
                        .rounded_full()
                        .w(relative(value.clamp(0.03, 1.)))
                        .bg(self.p.accent),
                ),
        )
    }
    pub fn progress_indeterminate(&mut self) {
        let offset = if self.cx.reduce_motion() {
            0.34
        } else {
            self.window.request_animation_frame();
            crate::app::feedback::indeterminate_offset()
        };
        self.push(
            div()
                .h(px(5.))
                .w_full()
                .bg(self.p.raised)
                .rounded_full()
                .overflow_hidden()
                .relative()
                .child(
                    div()
                        .absolute()
                        .top_0()
                        .bottom_0()
                        .left(relative(offset))
                        .w(relative(0.32))
                        .rounded_full()
                        .bg(self.p.accent),
                ),
        )
    }
    pub fn plot(&mut self, series: Vec<(Vec<[f64; 2]>, Rgba)>, cursor: Option<f64>) {
        let p = self.p;
        self.push(
            div().h(px(112.)).w_full().bg(p.bg).p_2().child(
                canvas(
                    |_, _, _| (),
                    move |bounds, _, window, _| {
                        let mut min = [f64::INFINITY; 2];
                        let mut max = [f64::NEG_INFINITY; 2];
                        for v in series.iter().flat_map(|(s, _)| s) {
                            for i in 0..2 {
                                min[i] = min[i].min(v[i]);
                                max[i] = max[i].max(v[i]);
                            }
                        }
                        if !min[0].is_finite() {
                            return;
                        }
                        let project = |[x, y]: [f64; 2]| {
                            let fraction = |a: f64, i: usize| {
                                ((a - min[i]) / (max[i] - min[i]).max(f64::EPSILON)) as f32
                            };
                            point(
                                bounds.left() + bounds.size.width * fraction(x, 0),
                                bounds.bottom() - bounds.size.height * fraction(y, 1),
                            )
                        };
                        for (values, color) in series {
                            let mut path = PathBuilder::stroke(px(1.5));
                            let mut start = true;
                            for v in values {
                                if !v.iter().all(|x| x.is_finite()) {
                                    start = true;
                                    continue;
                                }
                                if start {
                                    path.move_to(project(v));
                                    start = false
                                } else {
                                    path.line_to(project(v))
                                }
                            }
                            if let Ok(path) = path.build() {
                                window.paint_path(path, color);
                            }
                        }
                        if let Some(t) = cursor.filter(|t| *t >= min[0] && *t <= max[0]) {
                            let x = project([t, min[1]]).x;
                            let mut path = PathBuilder::stroke(px(1.));
                            path.move_to(point(x, bounds.top()));
                            path.line_to(point(x, bounds.bottom()));
                            if let Ok(path) = path.build() {
                                window.paint_path(path, p.text);
                            }
                        }
                    },
                )
                .size_full(),
            ),
        )
    }
    fn pad(&mut self, key: u64, label: &str, active: bool, joystick: bool) {
        let p = self.p;
        let handle = self.cx.weak_entity();
        self.push(
            div()
                .id(("pad", key))
                .bg(if active { p.accent } else { p.raised })
                .text_color(if active { p.on_action } else { p.text })
                .rounded_md()
                .p_2()
                .flex()
                .items_center()
                .justify_center()
                .child(label.to_owned())
                .when(joystick, |el| {
                    el.relative().size(px(108.)).child(
                        canvas(
                            move |bounds, _, cx| {
                                handle
                                    .update(cx, |hub, _| {
                                        hub.fields.pads.insert(key, bounds);
                                    })
                                    .ok();
                            },
                            |_, _, _, _| {},
                        )
                        .absolute()
                        .size_full(),
                    )
                })
                .when(self.enabled, |el| {
                    el.on_mouse_down(
                        MouseButton::Left,
                        self.cx.listener(move |hub, _, window, cx| {
                            hub.focus.focus(window, cx);
                            hub.fields.held = Some(key);
                            cx.notify();
                        }),
                    )
                }),
        );
    }
    pub fn hold(&mut self, label: &str, active: bool) -> bool {
        let key = self.key(label);
        self.pad(key, label, active, false);
        self.enabled && self.fields.held == Some(key)
    }
    pub fn stick(&mut self, label: &str) -> (i8, i8) {
        let key = self.key(label);
        let active = self.enabled && self.fields.held == Some(key);
        self.pad(key, label, active, true);
        let Some(b) = self.fields.pads.get(&key).filter(|_| active) else {
            return (0, 0);
        };
        let delta = self.window.mouse_position() - b.center();
        let axis = |v: f32| (v.clamp(-1., 1.) * 127.).round() as i8;
        (
            axis(2. * (delta.x / b.size.width)),
            axis(-2. * (delta.y / b.size.height)),
        )
    }
}
