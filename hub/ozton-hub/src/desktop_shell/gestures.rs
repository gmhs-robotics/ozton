use std::{cell::Cell, rc::Rc};

use super::*;
use crate::desktop_replay::{CubeHit, SceneView};

pub(super) enum CameraDrag {
    Orbit {
        last: Point<Pixels>,
        pivot: glam::Vec3,
    },
    Pan {
        button: MouseButton,
        last: Point<Pixels>,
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

    fn finish_cube_drag(&mut self, id: u64, event: &MouseUpEvent, cx: &mut Context<Self>) {
        let Some(pane) = self.views.get_mut(&id) else {
            return;
        };
        if !matches!(pane.drag, Some(CameraDrag::Cube { .. })) {
            return;
        }
        let Some(CameraDrag::Cube {
            dragged,
            hit,
            center,
            ..
        }) = pane.drag.take()
        else {
            return;
        };
        if dragged {
            cx.notify();
            return;
        }
        self.camera(id, |r, b, f| {
            let Some(hit) = hit.or_else(|| r.cube_hit(delta(event.position - center))) else {
                return;
            };
            r.begin_navigation(b, f);
            match hit {
                CubeHit::Target(dir) => {
                    r.animate_to(
                        glam::vec3(dir[0] as f32, dir[1] as f32, dir[2] as f32).normalize(),
                    );
                }
                CubeHit::Arrow(h, v) => r.animate_step_orbit(h as f32, v as f32),
            }
        });
        cx.notify();
    }

    pub(super) fn has_view_transitions(&self) -> bool {
        self.model.preview.has_view_transition()
            || self
                .model
                .field
                .tabs
                .iter()
                .any(|t| t.replay.has_view_transition())
    }

    pub(super) fn step_view_transitions(&mut self, dt: f32) {
        if self.model.preview.step_view_transition(dt) {
            if let Some(pane) = self.views.get_mut(&0) {
                pane.dirty = true;
            }
        }
        for tab in &mut self.model.field.tabs {
            if tab.replay.step_view_transition(dt) {
                if let Some(pane) = self.views.get_mut(&tab.id) {
                    pane.dirty = true;
                }
            }
        }
    }

    pub(super) fn gestures(&self, id: u64, focus: &FocusHandle, cx: &mut Context<Self>) -> Div {
        let mut area = div().absolute().inset_0().size_full().track_focus(focus);
        let view = cx.weak_entity();
        area = area.child(
            canvas(
                |_, _, _| (),
                move |_, _, window, _| {
                    let view_move = view.clone();
                    let view_up = view.clone();
                    window.on_mouse_event(move |event: &MouseMoveEvent, phase, _, cx| {
                        if phase == DispatchPhase::Capture {
                            let _ = view_move.update(cx, |hub, cx| {
                                hub.move_camera(id, event, cx);
                                if id == 0 && hub.model.robot_ui.connecting_from.is_some() {
                                    hub.model.robot_ui.pointer_in_viewport = hub
                                        .views
                                        .get(&0)
                                        .and_then(|pane| pane.local_pos(event.position));
                                    cx.notify();
                                }
                            });
                        }
                    });
                    window.on_mouse_event(move |event: &MouseUpEvent, phase, _, cx| {
                        if phase == DispatchPhase::Capture && event.button == MouseButton::Left {
                            let _ =
                                view_up.update(cx, |hub, cx| hub.finish_cube_drag(id, event, cx));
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
                    } else if button == MouseButton::Left {
                        hub.handle_robot_viewport_click(event.position, event.modifiers.shift);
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

    fn handle_robot_viewport_click(&mut self, position: Point<Pixels>, keep_placing: bool) {
        if self.model.robot_ui.port_popover_open {
            self.model.robot_ui.port_popover_open = false;
        }
        if self.model.robot_ui.placing_tag {
            let Some(hit) = self
                .views
                .get(&0)
                .and_then(|pane| pane.picked_surface(position))
            else {
                self.model
                    .fail("Click directly on a robot surface to place the AprilTag");
                return;
            };
            let Some(project) = &mut self.model.project else {
                return;
            };
            let mut tags = project.all_robot_tags();
            let idx = self.model.robot_ui.active_tag_index;
            if let Some(tag) = tags.get_mut(idx) {
                // Scene coordinates: X = right, Y = up, -Z = forward.
                tag.right_m = (f64::from(hit.x) * 1000.0).round() / 1000.0;
                tag.forward_m = (f64::from(-hit.z) * 1000.0).round() / 1000.0;
                tag.height_m = (f64::from(hit.y).max(0.005) * 1000.0).round() / 1000.0;
                let placed_id = tag.id;
                project.set_robot_tags(tags);
                self.model.dirty = true;
                if !keep_placing {
                    self.model.robot_ui.placing_tag = false;
                }
                if let Some(view) = self.views.get_mut(&0) {
                    view.dirty = true;
                }
                self.model
                    .succeed(format!("Placed AprilTag #{placed_id} on robot"));
            }
            return;
        }

        if self.model.robot_ui.connecting_from.is_some()
            || self.model.deployment.busy()
            || self.model.description.editing_device()
        {
            return;
        }

        let picked = self
            .views
            .get(&0)
            .and_then(|pane| pane.pick_ray(position))
            .and_then(|(origin, step)| {
                self.model
                    .preview_geometry
                    .robot()?
                    .pick_part(glam::Mat4::IDENTITY, origin, step)
            });

        let Some(picked) = picked else {
            let changed = self.model.robot_ui.part_popover_open
                || matches!(
                    self.model.robot_ui.selection,
                    Some(crate::desktop_robot::RobotSelection::CadPart(..))
                );
            self.model.robot_ui.part_popover_open = false;
            if matches!(
                self.model.robot_ui.selection,
                Some(crate::desktop_robot::RobotSelection::CadPart(..))
            ) {
                self.model.robot_ui.selection = None;
            }
            if changed {
                if let Some(view) = self.views.get_mut(&0) {
                    view.dirty = true;
                }
            }
            return;
        };

        // Clicking a recognized CAD motor or sensor directly opens its quick Smart Port popover.
        if let Some(bundle) = self.model.sim_config.bundle() {
            let device_id = bundle
                .constraints
                .motors
                .iter()
                .find(|m| m.occurrence == picked.occurrence)
                .map(|m| m.id.clone())
                .or_else(|| {
                    bundle
                        .constraints
                        .sensors
                        .iter()
                        .find(|s| s.occurrence == picked.occurrence)
                        .map(|s| s.id.clone())
                });
            if let Some(cid) = device_id {
                self.model.robot_ui.section = crate::desktop_robot::RobotSection::Hardware;
                self.model.robot_ui.selection =
                    Some(crate::desktop_robot::RobotSelection::CadComponent(cid));
                self.model.robot_ui.port_popover_open = true;
                self.model.robot_ui.part_popover_open = false;
                self.model.field.hide_sidebar = false;
                self.model.field.show_inspector_drawer = true;
                if let Some(view) = self.views.get_mut(&0) {
                    view.dirty = true;
                }
                return;
            }
        }

        let body_id = picked.body_id.unwrap_or_else(|| {
            self.model
                .sim_config
                .bundle()
                .and_then(|b| b.constraints.chassis_id().map(str::to_owned))
                .unwrap_or_else(|| "chassis".into())
        });
        let cad_part = crate::desktop_robot::PickedCadPart {
            occurrence: picked.occurrence.clone(),
            label: picked.label,
            body_id,
            anchor_3d: picked.hit_world,
            center_drivetrain_m: picked.center_drivetrain_m,
            volume_m3: picked.volume_m3,
            min_thickness_m: picked.min_thickness_m,
            planar_area_m2: picked.planar_area_m2,
        };
        self.model
            .sim_config
            .select_polycarbonate_by_occurrence(&picked.occurrence);
        self.model.robot_ui.selection =
            Some(crate::desktop_robot::RobotSelection::CadPart(cad_part));
        self.model.robot_ui.part_popover_open = true;
        self.model.robot_ui.port_popover_open = false;
        if let Some(view) = self.views.get_mut(&0) {
            view.dirty = true;
        }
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
        let down_center = center.clone();
        let hover_center = center;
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
                cx.listener(move |hub, e: &MouseDownEvent, _, cx| {
                    cx.stop_propagation();
                    let c = down_center.get();
                    let offset = delta(e.position - c);
                    let hit = hub.model.replay(id).and_then(|r| r.cube_hit(offset));
                    if hit.is_none() {
                        return;
                    }
                    let pivot = hub
                        .model
                        .replay(id)
                        .map_or(glam::Vec3::ZERO, |r| r.orbit_offset(None, false));
                    if let Some(pane) = hub.views.get_mut(&id) {
                        pane.drag = Some(CameraDrag::Cube {
                            start: e.position,
                            last: e.position,
                            pivot,
                            dragged: false,
                            hit,
                            center: c,
                        });
                    }
                    cx.notify();
                }),
            )
            .on_mouse_move(cx.listener(move |hub, e: &MouseMoveEvent, _, cx| {
                if matches!(
                    hub.views.get(&id).and_then(|p| p.drag.as_ref()),
                    Some(CameraDrag::Cube { dragged: true, .. })
                ) {
                    return;
                }
                let offset = delta(e.position - hover_center.get());
                let next = hub.model.replay(id).and_then(|r| r.cube_hit(offset));
                if let Some(pane) = hub.views.get_mut(&id) {
                    if pane.cube_hover != next {
                        pane.cube_hover = next;
                        cx.notify();
                    }
                }
            }))
            .on_hover(cx.listener(move |hub, hovered: &bool, _, cx| {
                if !hovered {
                    if let Some(pane) = hub.views.get_mut(&id) {
                        if pane.cube_hover.take().is_some() {
                            cx.notify();
                        }
                    }
                }
            }))
    }
}
