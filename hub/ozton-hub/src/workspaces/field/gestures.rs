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

mod camera;
mod piece_drag;
use camera::delta;
pub(crate) use camera::CameraDrag;

impl Hub {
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
        if sim.locked() || !tab.replay.gizmos().placement {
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

    fn live_field_sim(&self, id: u64) -> Option<&crate::sim::Sim> {
        let tab = self.model.field.tabs.iter().find(|t| t.id == id)?;
        let Source::Simulation(sim) = &tab.source else {
            return None;
        };
        if !sim.running() || !tab.replay.follow_live || !tab.replay.gizmos().controls {
            return None;
        }
        if tab.replay.current_scene(tab.default_view()) == SceneView::Robot
            && tab.geometry.robot().is_some()
        {
            return None;
        }
        Some(sim)
    }

    fn live_override_details(
        &self,
        id: u64,
    ) -> Option<ozton_simulator::games::override_game::wire::Details> {
        let sim = self.live_field_sim(id)?;
        let tab = self.model.field.tabs.iter().find(|t| t.id == id)?;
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
                    .unwrap_or(ozton_simulator::games::override_game::loaders::Loader::North);
                let toggle = status
                    .filter(|_| controllable)
                    .and_then(|s| s.toggle(end).ok());
                if toggle.is_some() && (event.click_count >= 2 || event.modifiers.shift) {
                    self.dispatch(
                        Command::SimField(id, SimFieldCommand::SendPlan(loader_id, toggle)),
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
            if pane.hovered_string.is_some() {
                area = area.cursor_pointer();
            } else if pane.placement_drag.is_some() || pane.piece_drag {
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
                                if id == 0 {
                                    if hub.model.robot_ui.section
                                        != crate::workspaces::robot::RobotSection::Pose
                                        || event.pressed_button != Some(MouseButton::Left)
                                    {
                                        hub.model.sim_config.cancel_joint_drag();
                                    } else if !hub.model.preview_geometry.robot_loading()
                                        && hub
                                            .model
                                            .sim_config
                                            .drag_joint(f32::from(event.position.x), false)
                                    {
                                        cx.notify();
                                        return;
                                    }
                                }
                                if hub.move_piece_drag(id, event, cx) {
                                    return;
                                }
                                hub.move_camera(id, event, cx);
                                hub.update_start_pose_pointer(id, event, cx);
                                hub.update_sim_field_hover(id, event, cx);
                                if id == 0 {
                                    if let Some(pane) = hub.views.get(&0) {
                                        let hover = pane
                                            .local_pos(event.position)
                                            .and_then(|pt| pane.strings.hit(pt));
                                        if hover != pane.hovered_string.as_deref() {
                                            cx.notify();
                                        }
                                    }
                                    if let (Some(drawing), Some(view)) =
                                        (hub.model.robot_ui.drawing.as_mut(), hub.views.get(&0))
                                    {
                                        if let (None, Some(matrix), Some(at)) = (
                                            event.pressed_button,
                                            view.matrix,
                                            view.local_pos(event.position),
                                        ) {
                                            drawing.pointer(matrix, view.local_rect(), at);
                                            cx.notify();
                                        }
                                    }
                                }
                                if id == 0 && hub.model.robot_ui.connecting_from().is_some() {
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
                                if id == 0
                                    && hub.model.robot_ui.section
                                        == crate::workspaces::robot::RobotSection::Pose
                                    && hub
                                        .model
                                        .sim_config
                                        .drag_joint(f32::from(event.position.x), true)
                                {
                                    cx.notify();
                                }
                                hub.finish_piece_drag(id, cx);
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
                            && ((event.modifiers.control
                                && hub.begin_piece_drag(id, event.position))
                                || hub.begin_start_pose_drag(id, event.position, cx)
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
                                if dist < camera::MENU_SLOP {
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
                let direction = if hub.model.prefs.reverse_wheel_zoom {
                    -1.
                } else {
                    1.
                };
                let wheel = direction * f32::from(e.delta.pixel_delta(px(36.)).y)
                    / camera::ZOOM_PIXELS_PER_STEP;
                hub.zoom_at(id, e.position, wheel, cx);
            }))
            .on_pinch(cx.listener(move |hub, e: &PinchEvent, _, cx| {
                hub.zoom_at(id, e.position, e.delta.ln_1p() / 0.35, cx);
            }))
    }

    fn handle_robot_viewport_click(&mut self, position: Point<Pixels>, shift: bool) {
        if self.model.robot_ui.adding == Some(Addition::String) {
            return;
        }
        if self.model.deployment.busy() || self.model.description.editing_device() {
            return;
        }

        if self.model.require_finished_component() {
            return;
        }
        use crate::{
            shell::context_menus::hit_test::RobotHitTarget, workspaces::robot::RobotSelection,
        };
        if self.model.robot_ui.section != crate::workspaces::robot::RobotSection::Pose
            && self.model.robot_ui.adding.is_none()
            && !shift
            && !self.model.sim_config.importing()
        {
            if let Some(id) = self
                .views
                .get(&0)
                .and_then(|pane| pane.strings.hit(pane.local_pos(position)?))
            {
                self.model.robot_ui.clear_modes();
                self.model.robot_ui.clear_selection();
                self.model
                    .robot_ui
                    .set_section(crate::workspaces::robot::RobotSection::Parts);
                self.model.sim_config.edit_string(id);
                self.model.field.inspector_open = Some(true);
                return;
            }
        }
        if matches!(
            self.model.robot_ui.adding,
            Some(Addition::Guide | Addition::Band)
        ) || (self.model.robot_ui.section == crate::workspaces::robot::RobotSection::Parts
            && self.model.sim_config.editing_route())
        {
            return;
        }
        let target = self.hit_test_robot_viewport(Some(position));
        if self.model.robot_ui.adding == Some(Addition::Tags) {
            if let RobotHitTarget::CadPart {
                surface_hit: Some(hit),
                ..
            } = target
            {
                self.place_apriltag(hit);
            } else {
                self.model.fail("Pick a flat chassis surface.");
            }
            return;
        }
        let selection = match target {
            RobotHitTarget::CadPart { part, .. } => RobotSelection::CadPart(part),
            RobotHitTarget::RubberBand { id, legacy: false } => RobotSelection::RubberBand(id),
            RobotHitTarget::RubberBand { id, legacy: true } => RobotSelection::RubberBandNet(id),
            RobotHitTarget::EmptySpace => {
                self.model.robot_ui.clear_selection();
                if let Some(view) = self.views.get_mut(&0) {
                    view.dirty = true;
                }
                return;
            }
        };
        use crate::workspaces::robot::{Addition, RobotSection};
        if self.model.robot_ui.section == RobotSection::Pose {
            if let RobotSelection::CadPart(part) = &selection {
                if let Some(pane) = self.views.get(&0) {
                    self.model.sim_config.begin_joint_drag(
                        &part.body_id,
                        f32::from(position.x),
                        f32::from(pane.bounds.get().size.width),
                    );
                }
            }
            return;
        }
        if self.model.robot_ui.adding == Some(Addition::Roller) {
            if matches!(&selection,RobotSelection::CadPart(part) if part.kind(self.model.sim_config.bundle())=="Sprocket")
            {
                self.model.robot_ui.selection = self.model.robot_ui.toggle(selection);
                if self.selected_sprockets().is_some() {
                    self.add_roller();
                }
            } else {
                self.model.robot_ui.notice = Some((false, "Select a sprocket.".into()));
            }
            return;
        }
        let selection = if shift {
            self.model.robot_ui.toggle(selection)
        } else {
            Some(selection)
        };
        if let Some(selection) = selection {
            self.inspect_robot_modification(selection);
        } else {
            self.model.robot_ui.clear_selection();
        }
    }

    pub(crate) fn inspect_robot_modification(
        &mut self,
        selection: crate::workspaces::robot::RobotSelection,
    ) {
        use crate::workspaces::robot::{RobotSection, RobotSelection};
        if self.model.require_finished_component() {
            return;
        }
        let unknown = matches!(&selection, RobotSelection::CadPart(part)
            if part.kind(self.model.sim_config.bundle()) == "Unidentified");
        let interaction = &mut self.model.robot_ui;
        let section = if unknown || interaction.section == RobotSection::Object {
            RobotSection::Object
        } else {
            RobotSection::Part
        };
        interaction.notice = None;
        interaction.set_section(section);
        if let RobotSelection::RubberBand(id) = &selection {
            if interaction.selection.as_ref() != Some(&selection) {
                self.model.sim_config.select_rubber_band(id);
            }
        }
        interaction.selection = Some(selection);
        self.model.field.inspector_open = Some(true);
        if let Some(view) = self.views.get_mut(&0) {
            view.dirty = true;
        }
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
