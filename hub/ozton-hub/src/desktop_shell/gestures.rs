use std::{cell::Cell, rc::Rc};

use super::*;
use crate::desktop_replay::SceneView;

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
            field = tab.replay.current_scene(tab.default_view()) == SceneView::Field;
            if let Source::Camera(view) = &mut tab.source {
                view.detach();
            }
        }
        if let Some(replay) = self.model.replay(id) {
            edit(replay, bounds, field);
            pane.dirty = true;
        }
    }
    pub(super) fn gestures(&self, id: u64, cx: &mut Context<Self>) -> Div {
        let mut area = div().absolute().inset_0().size_full().cursor_grab();
        for button in [MouseButton::Left, MouseButton::Right, MouseButton::Middle] {
            area = area.on_mouse_down(
                button,
                cx.listener(move |hub, e: &MouseDownEvent, w, cx| {
                    hub.focus.focus(w, cx);
                    if id != 0 {
                        hub.model.field.focus(id);
                    }
                    if let Some(view) = hub.views.get_mut(&id) {
                        view.drag = Some(e.position);
                    }
                    cx.notify();
                }),
            );
        }
        area.on_mouse_move(cx.listener(move |hub, e: &MouseMoveEvent, _, cx| {
            let Some(view) = hub.views.get_mut(&id) else {
                return;
            };
            let Some(button) = e.pressed_button else {
                view.drag = None;
                return;
            };
            if let Some(last) = view.drag {
                view.drag = Some(e.position);
                let pan = button != MouseButton::Left || e.modifiers.shift;
                hub.camera(id, |r, b, _| r.drag(delta(e.position - last), pan, b));
                cx.notify();
            }
        }))
        .on_scroll(cx.listener(move |hub, e: &ScrollEvent, _, cx| {
            let Some(view) = hub.views.get(&id) else {
                return;
            };
            let d = delta(e.position - view.bounds.get().center());
            let wheel = f32::from(e.delta.pixel_delta(px(36.)).y) / 80.;
            hub.camera(id, |r, b, f| r.zoom(d, b, wheel, f));
            cx.notify();
        }))
        .on_pinch(cx.listener(move |hub, e: &PinchEvent, _, cx| {
            let Some(view) = hub.views.get(&id) else {
                return;
            };
            let d = delta(e.position - view.bounds.get().center());
            hub.camera(id, |r, b, f| r.zoom(d, b, e.delta.ln_1p() / 0.35, f));
            cx.notify();
        }))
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
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(move |hub, e: &MouseDownEvent, _, _| {
                    if let Some(v) = hub.views.get_mut(&id) {
                        v.cube_drag = Some(e.position);
                    }
                }),
            )
            .on_mouse_move(cx.listener(move |hub, e: &MouseMoveEvent, _, cx| {
                let Some(view) = hub.views.get_mut(&id) else {
                    return;
                };
                if !e.dragging() {
                    view.cube_drag = None;
                    return;
                }
                if let Some(last) = view.cube_drag {
                    view.cube_drag = Some(e.position);
                    hub.camera(id, |r, _, _| r.rotate(delta(e.position - last) * 0.018));
                    cx.notify();
                }
            }))
            .on_click(cx.listener(move |hub, e: &ClickEvent, _, cx| {
                if let ClickEvent::Mouse(m) = e {
                    if delta(m.up.position - m.down.position).length() > 3. {
                        return;
                    }
                }
                hub.camera(id, |r, _, _| {
                    if e.click_count() == 2 {
                        r.reset_camera()
                    } else {
                        r.align(delta(e.position() - center.get()))
                    }
                });
                cx.notify();
            }))
    }
}
