use std::{cell::Cell, rc::Rc};

use gpui::{prelude::*, *};

use crate::{
    replay::{CubeHit, SceneView},
    scene::{self, PlacementPart},
    shell::{
        commands::{Command, SimFieldCommand},
        Hub,
    },
    workspaces::field::Source,
};

#[derive(Clone, Copy)]
pub(crate) enum PlacementDrag {
    Translate { grab_offset_xy: [f32; 2] },
    Rotate,
}

impl PlacementDrag {
    pub(crate) fn part(self) -> PlacementPart {
        match self {
            Self::Translate { .. } => PlacementPart::Body,
            Self::Rotate => PlacementPart::Handle,
        }
    }
}

pub(crate) enum CameraDrag {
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
    pub(crate) fn camera(
        &mut self,
        id: u64,
        edit: impl FnOnce(&mut crate::replay::Replay, emath::Rect, bool),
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

    pub(crate) fn has_view_transitions(&self) -> bool {
        self.model.preview.has_view_transition()
            || self
                .model
                .field
                .tabs
                .iter()
                .any(|t| t.replay.has_view_transition())
    }

    pub(crate) fn step_view_transitions(&mut self, dt: f32) {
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

    fn unlocked_sim_pose(&self, id: u64) -> Option<(scene::Pose, scene::Config)> {
        let tab = self.model.field.tabs.iter().find(|t| t.id == id)?;
        let Source::Simulation(sim) = &tab.source else {
            return None;
        };
        if sim.locked() {
            return None;
        }
        if let Some(crate::workspaces::field::Data::Telemetry(data)) = &tab.data {
            if data.scene_session(tab.replay.follow_live).is_some() {
                return None;
            }
        }
        let [x, y, h] = sim.start_pose();
        Some((
            scene::Pose {
                x: x as f32,
                y: y as f32,
                h: h as f32,
            },
            tab.geometry.cfg.clone(),
        ))
    }

    fn begin_start_pose_drag(
        &mut self,
        id: u64,
        position: Point<Pixels>,
        cx: &mut Context<Self>,
    ) -> bool {
        let Some((pose, cfg)) = self.unlocked_sim_pose(id) else {
            return false;
        };
        let Some((origin, step)) = self.views.get(&id).and_then(|pane| pane.pick_ray(position))
        else {
            return false;
        };
        let Some(hit) = scene::placement::hit_test(origin, step, pose, &cfg) else {
            return false;
        };
        let drag = match hit {
            PlacementPart::Handle => PlacementDrag::Rotate,
            PlacementPart::Body => {
                let grab_offset_xy = scene::placement::ray_ground_point(origin, step, 0.0)
                    .map_or([0.0, 0.0], |[gx, gy]| [pose.x - gx, pose.y - gy]);
                PlacementDrag::Translate { grab_offset_xy }
            }
        };
        if let Some(pane) = self.views.get_mut(&id) {
            pane.placement_drag = Some(drag);
            pane.placement_hover = Some(hit);
            pane.dirty = true;
        }
        cx.notify();
        true
    }

    fn update_start_pose_pointer(
        &mut self,
        id: u64,
        event: &MouseMoveEvent,
        cx: &mut Context<Self>,
    ) {
        if id == 0 {
            return;
        }
        let active_drag = self.views.get(&id).and_then(|pane| pane.placement_drag);
        if let Some(drag) = active_drag {
            if event.pressed_button != Some(MouseButton::Left) {
                self.finish_start_pose_drag(id, cx);
                return;
            }
            let Some((pose, cfg)) = self.unlocked_sim_pose(id) else {
                self.finish_start_pose_drag(id, cx);
                return;
            };
            let Some((origin, step)) = self
                .views
                .get(&id)
                .and_then(|pane| pane.pick_ray(event.position))
            else {
                return;
            };
            let updated = match drag {
                PlacementDrag::Translate { grab_offset_xy } => {
                    scene::placement::ray_ground_point(origin, step, 0.0).map(|[gx, gy]| {
                        (
                            f64::from(gx + grab_offset_xy[0]),
                            f64::from(gy + grab_offset_xy[1]),
                            f64::from(pose.h),
                        )
                    })
                }
                PlacementDrag::Rotate => scene::placement::ray_ground_point(origin, step, 0.024)
                    .and_then(|target| {
                        let mut h = scene::placement::heading_toward(
                            [pose.x, pose.y],
                            target,
                            cfg.clockwise_heading,
                        )?;
                        if event.modifiers.shift {
                            let step_rad = 15.0_f32.to_radians();
                            h = (h / step_rad).round() * step_rad;
                        }
                        Some((f64::from(pose.x), f64::from(pose.y), f64::from(h)))
                    }),
            };
            if let Some((x, y, h)) = updated {
                if let Some(tab) = self.model.field.tab_mut(id) {
                    if let Source::Simulation(sim) = &mut tab.source {
                        if sim.set_start_pose(x, y, h) {
                            let next = sim.start_pose().map(|v| v as f32);
                            if let Some(crate::workspaces::field::Data::Telemetry(data)) =
                                &mut tab.data
                            {
                                data.fallback_pose = Some(next);
                            }
                            if let Some(pane) = self.views.get_mut(&id) {
                                pane.dirty = true;
                            }
                            cx.notify();
                        }
                    }
                }
            }
            return;
        }

        if event.pressed_button.is_some() {
            return;
        }
        let next_hover = self.unlocked_sim_pose(id).and_then(|(pose, cfg)| {
            let (origin, step) = self.views.get(&id)?.pick_ray(event.position)?;
            scene::placement::hit_test(origin, step, pose, &cfg)
        });
        if let Some(pane) = self.views.get_mut(&id) {
            if pane.placement_hover != next_hover {
                pane.placement_hover = next_hover;
                pane.dirty = true;
                cx.notify();
            }
        }
    }

    fn finish_start_pose_drag(&mut self, id: u64, cx: &mut Context<Self>) {
        if let Some(pane) = self.views.get_mut(&id) {
            if pane.placement_drag.take().is_some() {
                pane.dirty = true;
                cx.notify();
            }
        }
    }

    fn live_override_details(
        &self,
        id: u64,
    ) -> Option<ozton_sim_core::games::override_game::wire::Details> {
        let tab = self.model.field.tabs.iter().find(|t| t.id == id)?;
        let Source::Simulation(sim) = &tab.source else {
            return None;
        };
        if !sim.running() || !tab.replay.follow_live {
            return None;
        }
        if tab.replay.current_scene(tab.default_view()) == SceneView::Robot
            && tab.geometry.robot().is_some()
        {
            return None;
        }
        let layout = match &tab.data {
            Some(crate::workspaces::field::Data::Telemetry(data)) => {
                tab.replay.field_layout(data.layout)
            }
            _ => tab.replay.field_layout(None),
        };
        if layout == scene::FieldLayout::Empty {
            return None;
        }
        self.views
            .get(&id)
            .and_then(|pane| pane.sim_score.as_ref())
            .and_then(crate::sim::field_actions::parse_override_details)
            .or_else(|| sim.latest_override_details())
    }

    fn update_sim_field_hover(&mut self, id: u64, event: &MouseMoveEvent, cx: &mut Context<Self>) {
        if id == 0 || event.pressed_button.is_some() {
            return;
        }
        let busy = self
            .views
            .get(&id)
            .is_some_and(|p| p.drag.is_some() || p.placement_drag.is_some());
        if busy {
            return;
        }
        let next_hover = self.live_override_details(id).and_then(|details| {
            let (origin, step) = self.views.get(&id)?.pick_ray(event.position)?;
            scene::field_picking::pick(origin, step, Some(&details)).map(|hit| hit.target)
        });
        if let Some(pane) = self.views.get_mut(&id) {
            if pane.sim_hover != next_hover {
                pane.sim_hover = next_hover;
                pane.dirty = true;
                cx.notify();
            }
        }
    }

    fn handle_sim_field_click(
        &mut self,
        id: u64,
        event: &MouseDownEvent,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> bool {
        let Some(details) = self.live_override_details(id) else {
            return false;
        };
        let picked = self
            .views
            .get(&id)
            .and_then(|pane| pane.pick_ray(event.position))
            .and_then(|(origin, step)| scene::field_picking::pick(origin, step, Some(&details)));
        let Some(hit) = picked else {
            if let Some(pane) = self.views.get_mut(&id) {
                if pane.sim_selected.take().is_some() || pane.sim_popover_open {
                    pane.sim_popover_open = false;
                    pane.dirty = true;
                    cx.notify();
                }
            }
            return false;
        };

        match hit.target {
            scene::FieldPickTarget::Loader(loader_id) => {
                let status = details.loaders.as_ref();
                let controllable = hit.target.is_controllable_loader(status);
                let end = hit
                    .target
                    .loader_end()
                    .unwrap_or(ozton_sim_core::games::override_game::loaders::Loader::North);
                if controllable && (event.click_count >= 2 || event.modifiers.shift) {
                    self.dispatch(
                        Command::SimField(id, SimFieldCommand::ToggleLift(end)),
                        window,
                        cx,
                    );
                    if let Some(pane) = self.views.get_mut(&id) {
                        pane.sim_selected = Some(scene::FieldPickTarget::Loader(loader_id));
                        pane.dirty = true;
                    }
                } else {
                    self.dispatch(
                        Command::SimField(
                            id,
                            SimFieldCommand::Select(
                                scene::FieldPickTarget::Loader(loader_id),
                                true,
                            ),
                        ),
                        window,
                        cx,
                    );
                }
            }
            scene::FieldPickTarget::Goal(_) | scene::FieldPickTarget::Toggle(_) => {
                self.dispatch(
                    Command::SimField(id, SimFieldCommand::Select(hit.target, true)),
                    window,
                    cx,
                );
            }
        }
        true
    }

    pub(crate) fn gestures(&self, id: u64, focus: &FocusHandle, cx: &mut Context<Self>) -> Div {
        let mut area = div().absolute().inset_0().size_full().track_focus(focus);
        if let Some(pane) = self.views.get(&id) {
            if pane.placement_drag.is_some() {
                area = area.cursor_grabbing();
            } else if pane.placement_hover.is_some() {
                area = area.cursor_grab();
            } else if pane.sim_hover.is_some() {
                area = area.cursor_pointer();
            }
        }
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
                                hub.update_start_pose_pointer(id, event, cx);
                                hub.update_sim_field_hover(id, event, cx);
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
                            let _ = view_up.update(cx, |hub, cx| {
                                hub.finish_cube_drag(id, event, cx);
                                hub.finish_start_pose_drag(id, cx);
                            });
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
                        if button == MouseButton::Left
                            && (hub.begin_start_pose_drag(id, event.position, cx)
                                || hub.handle_sim_field_click(id, event, window, cx))
                        {
                            cx.stop_propagation();
                            cx.notify();
                            return;
                        }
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
                        hub.open_field_viewport_menu(id, pos, window, cx);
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
        area.on_key_down(cx.listener(move |hub, e, window, cx| hub.viewport_key(id, e, window, cx)))
            .on_scroll(cx.listener(move |hub, e: &ScrollEvent, _, cx| {
                let wheel = f32::from(e.delta.pixel_delta(px(36.)).y) / 80.;
                hub.zoom_at(id, e.position, wheel, cx);
            }))
            .on_pinch(cx.listener(move |hub, e: &PinchEvent, _, cx| {
                hub.zoom_at(id, e.position, e.delta.ln_1p() / 0.35, cx);
            }))
    }

    fn handle_robot_viewport_click(&mut self, position: Point<Pixels>, keep_placing: bool) {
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
            if self.model.robot_ui.section == crate::workspaces::robot::RobotSection::Modifications
                && self.model.robot_ui.selection.take().is_some()
            {
                if let Some(view) = self.views.get_mut(&0) {
                    view.dirty = true;
                }
            }
            return;
        };

        let body_id = picked.body_id.unwrap_or_else(|| {
            self.model
                .sim_config
                .bundle()
                .and_then(|b| b.constraints.chassis_id().map(str::to_owned))
                .unwrap_or_else(|| "chassis".into())
        });
        let cad_part = crate::workspaces::robot::PickedCadPart {
            occurrence: picked.occurrence.clone(),
            label: picked.label,
            body_id,
            center_drivetrain_m: picked.center_drivetrain_m,
            volume_m3: picked.volume_m3,
            min_thickness_m: picked.min_thickness_m,
            planar_area_m2: picked.planar_area_m2,
        };
        self.inspect_robot_modification(crate::workspaces::robot::RobotSelection::CadPart(
            cad_part,
        ));
    }

    pub(crate) fn inspect_robot_modification(
        &mut self,
        selection: crate::workspaces::robot::RobotSelection,
    ) {
        self.model
            .robot_ui
            .set_section(crate::workspaces::robot::RobotSection::Modifications);
        self.model.robot_ui.selection = Some(selection);
        self.model.field.inspector_open = Some(true);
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

    pub(crate) fn cube(&self, id: u64, cube: Div, cx: &mut Context<Self>) -> impl IntoElement {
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
