use std::{cell::Cell, rc::Rc};

use super::*;
use crate::desktop_replay::SceneView;

pub(super) enum CameraDrag {
    Orbit {
        last: Point<Pixels>,
        pivot: glam::Vec3,
    },
    Pan {
        button: MouseButton,
        last: Point<Pixels>,
    },
}

fn rect(b: Bounds<Pixels>) -> emath::Rect {
    emath::Rect::from_min_size(
        emath::Pos2::ZERO,
        emath::vec2(b.size.width.into(), b.size.height.into()),
    )
}

fn delta(p: Point<Pixels>) -> emath::Vec2 {
    emath::vec2(p.x.into(), p.y.into())
}

impl Hub {
    pub(super) fn camera(
        &mut self,
        id: u64,
        edit: impl FnOnce(&mut crate::desktop_replay::Replay, emath::Rect, bool),
    ) {
        let Some(pane) = self.views.get_mut(&id) else {
            return;
        };
        let bounds = rect(pane.bounds.get());
        let mut field = self.model.preview_field;
        if let Some(tab) = self.model.field.tab_mut(id) {
            let robot = tab.replay.current_scene(tab.default_view()) == SceneView::Robot
                && tab.geometry.robot().is_some();
            field = !robot;
            if let Source::Camera(view) = &mut tab.source {
                view.detach();
            }
        }
        if let Some(replay) = self.model.replay(id) {
            edit(replay, bounds, field);
            pane.dirty = true;
        }
    }

    fn begin_drag(&mut self, id: u64, event: &MouseDownEvent, cx: &mut Context<Self>) {
        let pan = event.button == MouseButton::Middle || event.modifiers.control;
        if event.button == MouseButton::Middle && event.click_count == 2 {
            self.camera(id, |r, _, _| r.fit_view());
            return;
        }
        let surface = (!pan)
            .then(|| self.views[&id].picked_offset(event.position))
            .flatten();
        let mut pivot = glam::Vec3::ZERO;
        self.camera(id, |replay, bounds, field| {
            replay.begin_navigation(bounds, field);
            pivot = replay.orbit_offset(surface, field);
        });
        let last = event.position;
        self.views.get_mut(&id).unwrap().drag = Some(if pan {
            CameraDrag::Pan {
                button: event.button,
                last,
            }
        } else {
            CameraDrag::Orbit { last, pivot }
        });
        cx.notify();
    }

    fn move_camera(&mut self, id: u64, event: &MouseMoveEvent, cx: &mut Context<Self>) {
        let Some(mut drag) = self.views.get_mut(&id).and_then(|view| view.drag.take()) else {
            return;
        };
        match &mut drag {
            CameraDrag::Orbit { last, pivot }
                if event.pressed_button == Some(MouseButton::Right) =>
            {
                let movement = delta(event.position - *last);
                *last = event.position;
                self.camera(id, |r, _, _| r.orbit(movement * 0.009, pivot));
            }
            CameraDrag::Pan { button, last } if event.pressed_button == Some(*button) => {
                let movement = delta(event.position - *last);
                *last = event.position;
                self.camera(id, |r, bounds, _| r.pan_by(movement, bounds));
            }
            _ => return,
        }
        self.views.get_mut(&id).unwrap().drag = Some(drag);
        cx.notify();
    }

    pub(super) fn gestures(&self, id: u64, focus: &FocusHandle, cx: &mut Context<Self>) -> Div {
        let mut area = div().absolute().inset_0().size_full().track_focus(focus);
        let view = cx.weak_entity();
        area = area.child(
            canvas(
                |_, _, _| (),
                move |_, _, window, _| {
                    let view = view.clone();
                    window.on_mouse_event(move |event: &MouseMoveEvent, phase, _, cx| {
                        if phase == DispatchPhase::Capture {
                            let _ = view.update(cx, |hub, cx| hub.move_camera(id, event, cx));
                        }
                    });
                },
            )
            .absolute()
            .size_full(),
        );
        for button in [MouseButton::Left, MouseButton::Right, MouseButton::Middle] {
            let focus = focus.clone();
            area = area.on_mouse_down(
                button,
                cx.listener(move |hub, event: &MouseDownEvent, window, cx| {
                    focus.focus(window, cx);
                    if id != 0 {
                        hub.model.field.focus(id);
                    }
                    if button == MouseButton::Right {
                        cx.stop_propagation();
                        hub.begin_drag(id, event, cx);
                        if let Some(view) = hub.views.get_mut(&id) {
                            view.right_down = Some(event.position);
                        }
                    } else if button == MouseButton::Middle {
                        hub.begin_drag(id, event, cx);
                    }
                    cx.notify();
                }),
            );
            if button != MouseButton::Left {
                let release_in = cx.listener(move |hub, event: &MouseUpEvent, window, cx| {
                    let mut open_menu = None;
                    if let Some(view) = hub.views.get_mut(&id) {
                        view.drag = None;
                        if button == MouseButton::Right {
                            if let Some(start) = view.right_down.take() {
                                let dist = f32::from(event.position.x - start.x)
                                    .hypot(f32::from(event.position.y - start.y));
                                if dist < 5.0 {
                                    open_menu = Some(event.position);
                                }
                            }
                        }
                    }
                    if let Some(pos) = open_menu {
                        let items = hub.viewport_menu_items(id);
                        hub.open_context_menu(pos, items, window, cx);
                    }
                });
                let release_out = cx.listener(move |hub, _: &MouseUpEvent, _, _| {
                    if let Some(view) = hub.views.get_mut(&id) {
                        view.drag = None;
                        if button == MouseButton::Right {
                            view.right_down = None;
                        }
                    }
                });
                area = area
                    .on_mouse_up(button, release_in)
                    .on_mouse_up_out(button, release_out);
            }
        }
        area.on_key_down(cx.listener(move |hub, e, _, cx| hub.viewport_key(id, e, cx)))
            .on_scroll(cx.listener(move |hub, e: &ScrollEvent, _, cx| {
                let wheel = f32::from(e.delta.pixel_delta(px(36.)).y) / 80.;
                hub.zoom_at(id, e.position, wheel, cx);
            }))
            .on_pinch(cx.listener(move |hub, e: &PinchEvent, _, cx| {
                hub.zoom_at(id, e.position, e.delta.ln_1p() / 0.35, cx);
            }))
    }

    fn zoom_at(&mut self, id: u64, position: Point<Pixels>, wheel: f32, cx: &mut Context<Self>) {
        if wheel == 0. || !wheel.is_finite() {
            return;
        }
        let d = delta(position - self.views[&id].bounds.get().center());
        self.camera(id, |r, b, f| r.zoom(d, b, wheel, f));
        cx.notify();
    }

    pub(super) fn cube(&self, id: u64, cube: Div, cx: &mut Context<Self>) -> impl IntoElement {
        let center = Rc::new(Cell::new(Point::default()));
        let measure = center.clone();
        cube.id(("cube", id))
            .cursor_pointer()
            .occlude()
            .child(
                canvas(move |b, _, _| measure.set(b.center()), |_, _, _, _| {})
                    .absolute()
                    .size_full(),
            )
            .on_click(cx.listener(move |hub, e: &ClickEvent, _, cx| {
                hub.camera(id, |r, b, f| {
                    r.begin_navigation(b, f);
                    r.align(delta(e.position() - center.get()));
                });
                cx.notify();
            }))
    }
}
