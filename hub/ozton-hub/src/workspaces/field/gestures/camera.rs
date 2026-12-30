//! Pointer and gesture camera navigation shared by Robot, Field and detached viewports.
use super::*;
use crate::app::mouse::Motion;

// GPUI reports wheel and pointer movement in logical pixels.
pub(super) const ZOOM_PIXELS_PER_STEP: f32 = 80.;
pub(super) const MENU_SLOP: f32 = 5.;

pub(crate) enum CameraDrag {
    Mouse {
        button: MouseButton,
        last: Point<Pixels>,
        movement: Movement,
    },
    Cube {
        start: Point<Pixels>,
        last: Point<Pixels>,
        pivot: glam::Vec3,
        dragged: bool,
        hit: Option<CubeHit>,
        center: Point<Pixels>,
    },
}

pub(crate) enum Movement {
    Orbit(glam::Vec3),
    Pan,
    Zoom(Point<Pixels>),
}

fn rect(b: Bounds<Pixels>) -> emath::Rect {
    emath::Rect::from_min_size(
        emath::Pos2::ZERO,
        emath::vec2(b.size.width.into(), b.size.height.into()),
    )
}

pub(super) fn delta(p: Point<Pixels>) -> emath::Vec2 {
    emath::vec2(p.x.into(), p.y.into())
}

impl Hub {
    pub(crate) fn camera(
        &mut self,
        id: u64,
        edit: impl FnOnce(&mut crate::replay::Replay, emath::Rect, bool),
    ) {
        let Some(pane) = self.views.get_mut(&id) else {
            return;
        };
        let bounds = rect(pane.bounds.get());
        let mut field = self.model.preview_field && self.model.robot_ui.drawing.is_none();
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

    pub(super) fn begin_drag(&mut self, id: u64, event: &MouseDownEvent, cx: &mut Context<Self>) {
        if event.button == MouseButton::Middle
            && event.click_count == 2
            && !event.modifiers.shift
            && !event.modifiers.control
        {
            self.camera(id, |r, _, _| r.fit_view());
            cx.notify();
            return;
        }
        let Some(motion) = self
            .model
            .prefs
            .mouse_preset
            .motion(event.button, event.modifiers)
        else {
            return;
        };
        let last = event.position;
        let surface = (motion == Motion::Orbit)
            .then(|| self.views[&id].picked_offset(last))
            .flatten();
        let mut pivot = glam::Vec3::ZERO;
        self.camera(id, |replay, bounds, field| {
            replay.begin_navigation(bounds, field);
            if motion == Motion::Orbit {
                pivot = replay.orbit_offset(surface, field);
            }
        });
        // Latch the gesture and its pivot until release, even if a modifier changes.
        let movement = match motion {
            Motion::Orbit => Movement::Orbit(pivot),
            Motion::Pan => Movement::Pan,
            Motion::Zoom => Movement::Zoom(last),
        };
        self.views.get_mut(&id).unwrap().drag = Some(CameraDrag::Mouse {
            button: event.button,
            last,
            movement,
        });
        cx.notify();
    }

    pub(super) fn move_camera(&mut self, id: u64, event: &MouseMoveEvent, cx: &mut Context<Self>) {
        let Some(view) = self.views.get_mut(&id) else {
            return;
        };
        if view
            .right_down
            .is_some_and(|start| delta(event.position - start).length() >= MENU_SLOP)
        {
            view.right_down = None;
        }
        let Some(mut drag) = view.drag.take() else {
            return;
        };
        match &mut drag {
            CameraDrag::Mouse {
                button,
                last,
                movement,
            } if event.pressed_button == Some(*button) => {
                let distance = delta(event.position - *last);
                *last = event.position;
                match movement {
                    Movement::Orbit(pivot) => {
                        self.camera(id, |r, _, _| r.orbit(distance * 0.009, pivot))
                    }
                    Movement::Pan => self.camera(id, |r, bounds, _| r.pan_by(distance, bounds)),
                    Movement::Zoom(origin) => {
                        self.zoom_at(id, *origin, -distance.y / ZOOM_PIXELS_PER_STEP, cx)
                    }
                }
            }
            CameraDrag::Cube {
                start,
                last,
                pivot,
                dragged,
                hit,
                ..
            } if event.pressed_button == Some(MouseButton::Left) => {
                if !*dragged {
                    if matches!(*hit, Some(CubeHit::Arrow(..))) {
                        self.views.get_mut(&id).unwrap().drag = Some(drag);
                        return;
                    }
                    let d = delta(event.position - *start);
                    if d.x.hypot(d.y) < 4.0 {
                        self.views.get_mut(&id).unwrap().drag = Some(drag);
                        return;
                    }
                    *dragged = true;
                    if let Some(pane) = self.views.get_mut(&id) {
                        pane.cube_hover = None;
                    }
                }
                let movement = delta(event.position - *last);
                *last = event.position;
                self.camera(id, |r, b, f| {
                    r.begin_navigation(b, f);
                    r.orbit(movement * 0.009, pivot);
                });
            }
            _ => return,
        }
        self.views.get_mut(&id).unwrap().drag = Some(drag);
        cx.notify();
    }

    pub(super) fn scroll_camera(&mut self, id: u64, event: &ScrollEvent, cx: &mut Context<Self>) {
        let movement = delta(event.delta.pixel_delta(px(36.)));
        if movement == emath::Vec2::ZERO || !movement.x.is_finite() || !movement.y.is_finite() {
            return;
        }
        if event.source == ScrollSource::Touch || (event.delta.precise() && event.modifiers.alt) {
            self.camera(id, |replay, bounds, field| {
                replay.begin_navigation(bounds, field);
                let mut pivot = replay.orbit_offset(None, field);
                replay.orbit(movement * 0.009, &mut pivot);
            });
        } else if event.delta.precise() && !event.modifiers.control {
            self.camera(id, |replay, bounds, field| {
                replay.begin_navigation(bounds, field);
                replay.pan_by(movement, bounds);
            });
        } else {
            let direction = if self.model.prefs.reverse_wheel_zoom {
                -1.
            } else {
                1.
            };
            self.zoom_at(
                id,
                event.position,
                direction * movement.y / ZOOM_PIXELS_PER_STEP,
                cx,
            );
            return;
        }
        cx.notify();
    }

    pub(super) fn zoom_at(
        &mut self,
        id: u64,
        position: Point<Pixels>,
        wheel: f32,
        cx: &mut Context<Self>,
    ) {
        if wheel == 0. || !wheel.is_finite() {
            return;
        }
        let Some(pane) = self.views.get(&id) else {
            return;
        };
        let d = delta(position - pane.bounds.get().center());
        self.camera(id, |r, b, f| r.zoom(d, b, wheel, f));
        cx.notify();
    }
}
