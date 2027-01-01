use std::{cell::Cell, rc::Rc, sync::Arc};

use gpui::{prelude::*, *};
use ozton_simulator::{field::judging::Finding, games::FieldControl};

use super::{gestures, Data, Source, SplitMode};
use crate::{
    render3d::Viewport,
    replay::{CubeHit, Replay, SceneView},
    shell::{resize, Hub, Page},
    theme::Palette,
    ui::icons::{self, icon},
    workspaces::robot::{object::SetupAppearance, RobotSection, RobotSelection},
    App as Model,
};

mod statistics;

#[derive(Default)]
pub(crate) struct Pane {
    pub dirty: bool,
    pub bounds: Rc<Cell<Bounds<Pixels>>>,
    pub drag: Option<gestures::CameraDrag>,
    pub placement_hover: Option<crate::scene::PlacementPart>,
    pub placement_drag: Option<gestures::PlacementDrag>,
    pub piece_drag: bool,
    pub sim_hover: Option<crate::scene::FieldPickTarget>,
    pub sim_selected: Option<crate::scene::FieldPickTarget>,
    pub sim_popover_open: bool,
    pub right_down: Option<Point<Pixels>>,
    pub cube_hover: Option<CubeHit>,
    pub focus: Option<FocusHandle>,
    image_bounds: Rc<Cell<Bounds<Pixels>>>,
    gpu: Viewport,
    pacer: ozton_graphics::FramePacer,
    pub(crate) matrix: Option<glam::Mat4>,
    pending_matrix: Option<glam::Mat4>,
    pub(super) comparisons: Vec<(String, [f64; 3])>,
    pending_comparisons: Vec<(String, [f64; 3])>,
    cloud: Option<Arc<super::particles::Cloud>>,
    pending_cloud: Option<Arc<super::particles::Cloud>>,
    pub(crate) findings: Vec<Finding>,
    pending_findings: Vec<Finding>,
    pub(crate) edition: String,
    pending_edition: String,
    pub(crate) controls: Vec<FieldControl>,
    pending_controls: Vec<FieldControl>,
    pub(crate) sim_score: Option<ozton_simulator::ScoreRecord>,
    pending_score: Option<ozton_simulator::ScoreRecord>,
    submitted_pixels: [u32; 2],
    submitted_size: [f32; 2],
    presented_size: Option<[f32; 2]>,
    last_scene: Option<FieldSceneState>,
    last_robot_selection: Option<RobotSelection>,
    last_robot_origins: bool,
    pub strings: std::rc::Rc<crate::workspaces::robot::strings::Traces>,
    pub hovered_string: Option<String>,
    last_focus: Option<crate::workspaces::robot::focus::Focus>,
    last_string: Option<crate::workspaces::robot::strings::Preview>,
    last_hide_saved_strings: bool,
    previous_view: Option<crate::replay::Navigation>,
    revision: (String, bool),
    time: f64,
    video: Option<Arc<RenderImage>>,
}
#[derive(PartialEq)]
struct FieldSceneState {
    estimate_revision: u64,
    layout: crate::scene::FieldLayout,
    fallback_pose: Option<[f32; 3]>,
    show_handle: bool,
    gizmos: crate::scene::Gizmos,
    snapshot: Option<ozton_scene::resolution::SnapshotId>,
    policy: ozton_scene::resolution::Policy,
    comparisons: Vec<(String, [f64; 3])>,
}

impl Pane {
    pub(super) fn local_rect(&self) -> emath::Rect {
        let bounds = self.image_bounds.get();
        emath::Rect::from_min_size(
            emath::Pos2::ZERO,
            emath::vec2(f32::from(bounds.size.width), f32::from(bounds.size.height)),
        )
    }
    pub fn local_pos(&self, position: Point<Pixels>) -> Option<emath::Pos2> {
        let bounds = self.image_bounds.get();
        let width = f32::from(bounds.size.width);
        let height = f32::from(bounds.size.height);
        if width < 2. || height < 2. {
            return None;
        }
        Some(emath::pos2(
            f32::from(position.x - bounds.origin.x),
            f32::from(position.y - bounds.origin.y),
        ))
    }

    pub fn pick_ray(&self, position: Point<Pixels>) -> Option<(glam::Vec3, glam::Vec3)> {
        let frame = self.gpu.picking.as_ref()?;
        let bounds = self.image_bounds.get();
        let d = position - bounds.center();
        let width = f32::from(bounds.size.width);
        let height = f32::from(bounds.size.height);
        if width < 2. || height < 2. {
            return None;
        }
        let pointer = glam::vec2(2. * f32::from(d.x) / width, -2. * f32::from(d.y) / height);
        frame.ray_at(pointer)
    }

    pub fn picked_surface(&self, position: Point<Pixels>) -> Option<glam::Vec3> {
        let frame = self.gpu.picking.as_ref()?;
        let bounds = self.image_bounds.get();
        let d = position - bounds.center();
        let width = f32::from(bounds.size.width);
        let height = f32::from(bounds.size.height);
        if width < 2. || height < 2. {
            return None;
        }
        let pointer = glam::vec2(2. * f32::from(d.x) / width, -2. * f32::from(d.y) / height);
        frame.surface_at(pointer)
    }

    pub fn picked_offset(&self, position: Point<Pixels>) -> Option<(glam::Vec3, f32)> {
        let frame = self.gpu.picking.as_ref()?;
        let target = frame.target?;
        let hit = self.picked_surface(position)?;
        Some((hit - target, frame.eye.distance(target)))
    }

    pub fn pending(&self) -> bool {
        self.gpu.pending()
    }
    pub fn release(&mut self, cx: &mut App) {
        for image in [self.gpu.image.take().map(|i| i.key), self.video.take()]
            .into_iter()
            .flatten()
        {
            cx.drop_image(image, None);
        }
    }
}
impl Model {
    pub(crate) fn setup_simulation(&mut self) {
        if self.project.is_some() {
            self.field.configure(Source::Simulation(Default::default()));
            self.page = Page::Field;
            self.field.inspector_open = Some(true);
        }
    }

    pub(crate) fn replay(&mut self, id: u64) -> Option<&mut Replay> {
        if id == 0 {
            Some(&mut self.preview)
        } else {
            Some(&mut self.field.tab_mut(id)?.replay)
        }
    }
}
impl Hub {
    pub(crate) fn viewports(&mut self, p: Palette, w: &mut Window, cx: &mut Context<Self>) -> Div {
        let robot = self.model.page == Page::Robot;
        let ids = if robot {
            self.model.prepare_preview();
            vec![0]
        } else {
            self.model.prepare_field_geometry();
            self.model.field.visible()
        };
        let below = self.model.field.split_mode() == SplitMode::SplitBelow;
        let split_measurement = self.split_bounds.clone();
        let mut host = div()
            .relative()
            .flex()
            .flex_1()
            .min_w_0()
            .min_h_0()
            .gap_px()
            .bg(p.border)
            .when(below, |el| el.flex_col())
            .child(
                canvas(move |b, _, _| split_measurement.set(b), |_, _, _, _| {})
                    .absolute()
                    .size_full(),
            );
        if ids.is_empty() {
            use crate::{scene::FieldLayout, ui::Button};
            let field = &self.model.field;
            let layout = field.draft_layout;
            let estimate = field.draft_estimate;
            let setup = host
                .items_center()
                .justify_center()
                .bg(p.bg)
                .flex_col()
                .gap_3()
                .child(icons::icon_sized("field", p.dim, 36.))
                .child(
                    div()
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_size(crate::theme::ui_px(18.))
                        .child("New session"),
                );
            if !field.choosing_field() {
                let summary = if estimate {
                    format!("{} · Estimated physics", layout.label())
                } else {
                    layout.label().to_owned()
                };
                let setup = setup.child(div().text_color(p.muted).child(summary));
                if field.draft.is_some() {
                    return setup.child("Finish adding the source in the inspector.");
                }
                return setup
                    .child(
                        div()
                            .text_color(p.muted)
                            .child(if self.model.project.is_some() {
                                "Live sources record automatically."
                            } else {
                                "Open a project to record live sources."
                            }),
                    )
                    .child(self.source_button("new-source", true, p, cx))
                    .child(
                        Button::Quiet
                            .component("change-field", true, p)
                            .label("Back")
                            .on_click(cx.listener(|hub, _, _, cx| {
                                hub.model.field.choosing_sources = false;
                                cx.notify();
                            })),
                    );
            }
            let choice = |selected| {
                if selected {
                    Button::Selected
                } else {
                    Button::Secondary
                }
            };
            return setup
                .child(div().text_color(p.muted).child("Field"))
                .child(
                    div().flex().flex_wrap().justify_center().gap_1().children(
                        [FieldLayout::Empty, FieldLayout::Skills, FieldLayout::Match]
                            .into_iter()
                            .enumerate()
                            .map(|(index, option)| {
                                choice(option == layout)
                                    .component(("new-field", index), true, p)
                                    .label(option.label())
                                    .on_click(cx.listener(move |hub, _, _, cx| {
                                        hub.model.field.draft_layout = option;
                                        if option == FieldLayout::Empty {
                                            hub.model.field.draft_estimate = false;
                                        }
                                        cx.notify();
                                    }))
                            }),
                    ),
                )
                .child(
                    div()
                        .text_color(p.muted)
                        .child("Physics for unobserved pieces and fixtures"),
                )
                .child(
                    div().flex().gap_1().children(
                        [(false, "Off"), (true, "Estimate")]
                            .into_iter()
                            .map(|(value, label)| {
                                let available = !value || layout != FieldLayout::Empty;
                                choice(estimate == value)
                                    .component(("new-physics", usize::from(value)), available, p)
                                    .label(label)
                                    .when(available, |button| {
                                        button.on_click(cx.listener(move |hub, _, _, cx| {
                                            hub.model.field.draft_estimate = value;
                                            cx.notify();
                                        }))
                                    })
                            }),
                    ),
                )
                .child(
                    Button::Primary
                        .component("choose-sources", true, p)
                        .label(if field.draft.is_some() {
                            "Configure simulation"
                        } else {
                            "Choose sources"
                        })
                        .on_click(cx.listener(|hub, _, _, cx| {
                            hub.model.field.choosing_sources = true;
                            cx.notify();
                        })),
                );
        }
        if ids.len() == 2 {
            let ratio = self.model.prefs.split_ratio();
            let width = f32::from(self.split_bounds.get().size.width) / self.model.prefs.ui_scale();
            let mut group = |id, fraction| {
                if self.model.field.is_tiled() {
                    return self.labeled_pane(id, p, w, cx);
                }
                let width = if below { width } else { width * fraction };
                div()
                    .flex()
                    .flex_col()
                    .flex_1()
                    .min_w_0()
                    .min_h_0()
                    .overflow_hidden()
                    .child(self.sessions(Some(id), width, p, cx))
                    .child(self.pane(id, p, w, cx))
            };
            let first = group(ids[0], ratio);
            let second = group(ids[1], 1. - ratio);
            let first_wrap = div()
                .flex()
                .flex_none()
                .min_w_0()
                .min_h_0()
                .when_else(
                    below,
                    |el| el.w_full().h(relative(ratio)),
                    |el| el.h_full().w(relative(ratio)),
                )
                .child(first);
            let splitter = if below {
                self.h_splitter(
                    "split-resize-h",
                    resize::PanelTarget::SplitViewport { horizontal: false },
                    p,
                    cx,
                )
            } else {
                self.v_splitter(
                    "split-resize-v",
                    resize::PanelTarget::SplitViewport { horizontal: true },
                    p,
                    cx,
                )
            };
            let second_wrap = div().flex().flex_1().min_w_0().min_h_0().child(second);
            return host.child(first_wrap).child(splitter).child(second_wrap);
        }
        let tiled = ids.len() > 1;
        for id in ids {
            host = host.child(if tiled {
                self.labeled_pane(id, p, w, cx)
            } else {
                self.pane(id, p, w, cx)
            });
        }
        host
    }

    fn labeled_pane(&mut self, id: u64, p: Palette, w: &mut Window, cx: &mut Context<Self>) -> Div {
        let Some(tab) = self.model.field.tabs.iter().find(|t| t.id == id) else {
            return div();
        };
        let active = self.model.field.active == Some(id);
        let drives = self.model.controller_target() == Some(id);
        let label = div()
            .id(("pane-title", id))
            .flex_none()
            .flex()
            .items_center()
            .gap_2()
            .h(crate::theme::ui_px(27.))
            .px_2()
            .bg(if active { p.raised } else { p.panel })
            .text_size(crate::theme::ui_px(12.))
            .text_color(if active { p.text } else { p.muted })
            .cursor_pointer()
            .hover(move |el| el.bg(p.raised))
            .when(drives, |el| el.child(icon("controller", p.accent)))
            .child(div().min_w_0().truncate().child(tab.title()))
            .on_mouse_down(
                MouseButton::Right,
                cx.listener(move |hub, e: &MouseDownEvent, w, cx| {
                    cx.stop_propagation();
                    hub.open_context_menu(e.position, hub.tab_menu_items(id), w, cx);
                }),
            )
            .on_click(cx.listener(move |hub, _, w, cx| {
                hub.model.field.focus(id);
                hub.focus.focus(w, cx);
                cx.notify();
            }));
        div()
            .flex()
            .flex_col()
            .flex_1()
            .min_w_0()
            .min_h_0()
            .child(label)
            .child(self.pane(id, p, w, cx))
    }

    pub(crate) fn pane(
        &mut self,
        id: u64,
        p: Palette,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let pane_width = self
            .views
            .get(&id)
            .map_or(0., |pane| f32::from(pane.bounds.get().size.width));
        // Reserve room for the match clock and both alliance scores. Center
        // the scoreboard only when the full toolbar fits on either side.
        let available = pane_width / self.model.prefs.ui_scale();
        let scoreboard = (id != 0).then(|| self.scoreboard(id, p, w, cx)).flatten();
        let scoreboard_width = if scoreboard.is_some() { 300. } else { 0. };
        // Measured at the base UI scale, including edge insets and menu arrows.
        let compact = available < scoreboard_width + 410.;
        let toolbar_width = if compact { 265. } else { 410. };
        let stack_tools = scoreboard.is_some() && available < scoreboard_width + toolbar_width;
        let tools = self.scene_tools(id, compact, p, cx);
        let pane = self.views.entry(id).or_default();
        let focus = pane.focus.get_or_insert_with(|| cx.focus_handle()).clone();
        if pane.gpu.poll(cx) {
            pane.presented_size = Some(pane.submitted_size);
            pane.matrix = pane.pending_matrix.take();
            std::mem::swap(&mut pane.comparisons, &mut pane.pending_comparisons);
            pane.cloud = pane.pending_cloud.take();
            pane.findings = std::mem::take(&mut pane.pending_findings);
            pane.edition = std::mem::take(&mut pane.pending_edition);
            pane.controls = std::mem::take(&mut pane.pending_controls);
            pane.sim_score = pane.pending_score.take();
        }
        let bounds = pane.bounds.get();
        let mut size = [f32::from(bounds.size.width), f32::from(bounds.size.height)];
        let m = &mut self.model;
        let robot_focus = (id == 0).then(|| m.robot_focus()).flatten();
        let string = (id == 0).then(|| m.string_preview()).flatten();
        let inspection =
            id == 0 && m.robot_ui.section == crate::workspaces::robot::RobotSection::Inspection;
        let inspection_findings = if inspection {
            let root = m.root().map(std::path::Path::to_path_buf);
            let game = m.project.as_ref().map(|project| project.game);
            root.zip(game)
                .and_then(|(root, game)| m.sim_config.robot_inspection(&root, game))
                .unwrap_or_default()
                .to_vec()
        } else {
            Vec::new()
        };
        let mut video = None;
        let mut telemetry = None;
        let fps = m.prefs.graphics.fps;
        let mut scene_key = None;
        let (geometry, time, continuous) = if id == 0 {
            (
                &m.preview_geometry,
                m.sim_config.motion_frame().map_or(0., |frame| frame.time),
                false,
            )
        } else {
            let Some(tab) = m.field.tab_mut(id) else {
                return div();
            };
            match (&mut tab.source, &tab.data) {
                (Source::Camera(view), Some(Data::Camera(camera))) => {
                    scene_key = Some(FieldSceneState {
                        estimate_revision: tab.replay.estimate.borrow().revision,
                        layout: tab.replay.field_layout(),
                        fallback_pose: None,
                        show_handle: false,
                        gizmos: tab.replay.gizmos(),
                        snapshot: None,
                        policy: tab.replay.policy,
                        comparisons: Vec::new(),
                    });
                    video = view.sync(camera, &mut tab.replay);
                    if let Some(aspect) = view.aspect() {
                        size[0] = size[0].min(aspect * size[1]);
                        size[1] = size[0] / aspect;
                    }
                }
                (_, Some(Data::Telemetry(data))) => {
                    if (fps == 0 || fps > 60)
                        && (tab.replay.is_playing()
                            || (data.streaming
                                && tab.replay.follow_live
                                && data.viewport.is_some()))
                    {
                        w.request_animation_frame();
                    }
                    let show_handle = matches!(&tab.source, Source::Simulation(sim) if !sim.locked())
                        && data.scene_session(tab.replay.follow_live).is_none();
                    scene_key = Some(FieldSceneState {
                        estimate_revision: tab.replay.estimate.borrow().revision,
                        layout: tab.replay.field_layout(),
                        fallback_pose: data.fallback_pose,
                        show_handle,
                        gizmos: tab.replay.gizmos(),
                        snapshot: data.scene_snapshot(tab.replay.follow_live).map(Into::into),
                        policy: tab.replay.policy,
                        comparisons: tab.overlay_poses().to_vec(),
                    });
                    if let Some(session) = data.session.as_ref() {
                        telemetry = Some((session.duration, data.streaming));
                    }
                }
                _ => {}
            }
            (&tab.geometry, tab.replay.t, tab.needs_live_frames())
        };
        if let Some(old) = std::mem::replace(&mut pane.video, video.clone()) {
            if video.as_ref().is_none_or(|v| !Arc::ptr_eq(&old, v)) {
                cx.drop_image(old, None);
            }
        }
        let (revision, loaded) = geometry.revision();
        let pixels = size.map(|v| (v * w.scale_factor()).round() as u32);
        let placement_state = crate::scene::PlacementState {
            hover: pane.placement_hover,
            active: pane.placement_drag.map(|d| d.part()),
        };

        let frame = robot_focus.as_ref().and_then(|f| f.frame);
        if let Some(frame) = frame {
            if pane.previous_view.is_none() {
                pane.previous_view = Some(m.preview.navigation());
            }
            if m.robot_ui
                .drawing
                .as_mut()
                .is_some_and(|d| std::mem::take(&mut d.align_requested))
            {
                m.preview.align(frame.normal);
                pane.dirty = true;
            }
        } else if let Some(previous) = pane.previous_view.take() {
            m.preview.restore_navigation(previous);
            pane.dirty = true;
        }
        let show_origins = id == 0
            && (matches!(
                m.robot_ui.section,
                RobotSection::Chassis | RobotSection::AprilTags
            ) || (m.robot_ui.section == RobotSection::Devices
                && m.sim_config.editing_drivetrain()));
        let hide_saved_strings =
            id == 0 && (robot_focus.is_some() || string.is_some() || m.robot_ui.adding.is_some());

        pane.dirty |= pixels != pane.submitted_pixels
            || size != pane.submitted_size
            || pane.time != time
            || pane.last_scene != scene_key
            || pane.revision.0 != revision
            || pane.revision.1 != loaded
            || continuous
            || (id == 0
                && (pane.findings != inspection_findings
                    || pane.last_focus != robot_focus
                    || pane.last_string != string
                    || pane.last_hide_saved_strings != hide_saved_strings
                    || pane.last_robot_selection != m.robot_ui.selection
                    || pane.last_robot_origins != show_origins))
            || pane.gpu.image.as_ref().is_none_or(|image| !image.current());
        if pane.gpu.error.is_some() {
            pane.dirty = false;
        }
        // Keep the last rendered robot visible while the next draft is binding.
        if pane.dirty
            && !(id == 0 && geometry.robot_loading() && pane.revision.1)
            && !pane.gpu.pending()
            && pixels.iter().all(|&v| v > 1)
            && pane.pacer.admit(std::time::Instant::now(), fps)
        {
            pane.submitted_pixels = pixels;
            pane.submitted_size = size;
            pane.time = time;
            pane.last_scene = scene_key;
            if id == 0 {
                pane.last_robot_selection.clone_from(&m.robot_ui.selection);
                pane.last_robot_origins = show_origins;
                pane.last_focus.clone_from(&robot_focus);
                pane.last_hide_saved_strings = hide_saved_strings;
                pane.last_string.clone_from(&string);
            }
            pane.revision = (revision.to_owned(), loaded);
            pane.dirty = false;
            let rect = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(size[0], size[1]));
            pane.gpu.submit(
                &mut self.scenes,
                id,
                pixels,
                w.scale_factor(),
                p.deep,
                || {
                    pane.pending_findings.clear();
                    pane.pending_controls.clear();
                    pane.pending_score = None;
                    pane.pending_matrix = None;
                    pane.pending_comparisons.clear();
                    pane.pending_cloud = None;
                    if id == 0 {
                        let g = &m.preview_geometry;
                        let appearance = SetupAppearance {
                            string: string.as_ref(),
                            hide_saved_strings,
                            motion: m.sim_config.motion_frame().map(|f| &f.bodies),
                            bundle: m.sim_config.bundle(),
                            occurrences: m.selected_cad_occurrences(),
                            bands: m.robot_ui.selected().iter().filter_map(|item| match item {
                                RobotSelection::RubberBand(id) => Some(id.as_str()),
                                _ => None,
                            }).collect(),
                            show_origins,
                            focus:robot_focus.as_ref(),
                        };
                        pane.pending_matrix = m
                            .preview
                            .render_setup(
                                rect,
                                &g.cfg,
                                g.assets.as_deref(),
                                g.robot(),
                                m.preview_field,
                                &appearance,
                            )
                            .map(|cam| crate::render3d::Camera::matrix(&cam));
                        if pane.pending_matrix.is_some() {
                            crate::scene::draw_judgments(&inspection_findings);
                            pane.pending_edition =
                                super::rulebook::inspection_edition(g.game.id()).into();
                            pane.pending_findings = inspection_findings;
                        }
                    } else if let Some(tab) = m.field.tab_mut(id) {
                        match &tab.data {
                            Some(Data::Telemetry(data)) => {
                                if tab.replay.current_scene(tab.default_view()) == SceneView::Robot
                                {
                                    if let Some(robot) = tab.geometry.robot() {
                                        let live = data.sample_viewport(&tab.replay);
                                        tab.replay.render_robot(
                                            rect,
                                            data.scene_session(tab.replay.follow_live),
                                            &tab.geometry.cfg,
                                            robot,
                                            live.as_deref(),
                                        );
                                        return;
                                    }
                                }
                                if matches!(&tab.source, Source::Simulation(sim) if !sim.locked())
                                    && data.scene_session(tab.replay.follow_live).is_none()
                                {
                                    tab.replay.render_start_placement(
                                        rect,
                                        &tab.geometry,
                                        data.fallback_pose.unwrap_or_default(),
                                        tab.replay.field_layout(),
                                        placement_state,
                                    );
                                    return;
                                }
                                if tab.replay.gizmos().particles {
                                    pane.pending_cloud = data.scene_session(tab.replay.follow_live)
                                        .and_then(|session| super::particles::Cloud::sample(
                                            session, tab.replay.t, pane.cloud.as_ref(),
                                        ));
                                }
                                if let Some((matrix, score)) =
                                    tab.replay.render_data(rect, tab.entity, data, &tab.geometry)
                                {
                                    pane.pending_matrix = Some(matrix);
                                    if tab.replay.show_gizmos {
                                        let overlays=tab.overlay_poses();
                                        crate::scene::draw_comparison(&tab.geometry.cfg,tab.geometry.robot(),overlays);
                                        pane.pending_comparisons.extend_from_slice(overlays);
                                    }
                                    if let Some(score) = score {
                                        if let Source::Simulation(sim) = &tab.source {
                                            if tab.replay.gizmos().controls && data.streaming
                                                && tab.replay.follow_live

                                            {
                                                pane.pending_controls = sim.field_controls(&score);
                                                pane.pending_score = Some(score.clone());
                                                let details =
                                                    crate::sim::field_actions::parse_override_details(
                                                        &score,
                                                    );
                                                if let Some(hover) = pane
                                                    .sim_hover
                                                    .filter(|&h| Some(h) != pane.sim_selected)
                                                {
                                                    crate::scene::field_picking::draw_highlight(
                                                        hover,
                                                        details.as_ref(),
                                                        false,
                                                    );
                                                }
                                                if let Some(selected) = pane.sim_selected {
                                                    crate::scene::field_picking::draw_highlight(
                                                        selected,
                                                        details.as_ref(),
                                                        true,
                                                    );
                                                }
                                            }
                                        }
                                        pane.pending_edition = score.referee.manual;
                                        if tab.replay.gizmos().labels { pane.pending_findings = score.referee.findings; }
                                    }
                                }
                            }
                            Some(Data::Camera(camera)) => {
                                if let Source::Camera(view) = &tab.source {
                                    view.render(rect, camera, &tab.replay, &tab.geometry)
                                }
                            }
                            None => {}
                        }
                    }
                },
            );
        }
        if pane.gpu.pending() && pane.presented_size != Some(size) {
            w.request_animation_frame();
        }
        let pane_size = size;
        let size = pane.presented_size.unwrap_or(pane_size);
        let measurement = pane.bounds.clone();
        let image_measurement = pane.image_bounds.clone();
        // GPUI can lay out the resized pane before its GPU frame completes.
        // Keep projected overlays and picking in the displayed frame's space.
        let mut image = div()
            .relative()
            .flex_none()
            .w(px(size[0]))
            .h(px(size[1]))
            .child(
                canvas(
                    move |bounds, _, _| image_measurement.set(bounds),
                    |_, _, _, _| {},
                )
                .absolute()
                .size_full(),
            );
        if let Some(frame) = &pane.gpu.image {
            image = image.child(frame.element());
        }
        if let Some(frame) = video {
            image = image.child(img(frame).absolute().inset_0().size_full().opacity(0.5));
        }
        let current_plan = (id != 0)
            .then(|| {
                m.field.tabs.iter().find(|t| t.id == id).and_then(|t| {
                    let Source::Simulation(sim) = &t.source else {
                        return None;
                    };
                    (sim.running() && t.replay.follow_live).then(|| sim.current_override_plan())
                })
            })
            .flatten();
        if current_plan.is_none() {
            pane.sim_hover = None;
            pane.sim_selected = None;
            pane.sim_popover_open = false;
        }
        // Lay out live controls first so referee labels can avoid their hit targets.
        let mut occupied = Vec::new();
        let gizmos = m.replay(id).unwrap().gizmos();
        let has_field_overlay = gizmos.controls
            && (!pane.controls.is_empty()
                || pane.sim_hover.is_some()
                || (pane.sim_popover_open && pane.sim_selected.is_some()));
        let field_controls = pane.matrix.filter(|_| has_field_overlay).map(|matrix| {
            let (layer, bounds) = super::field_controls::overlay(
                pane,
                id,
                matrix,
                size,
                m.prefs.ui_scale(),
                current_plan,
                &m.prefs.keybindings,
                p,
                cx,
            );
            occupied = bounds;
            layer
        });
        let evidence = if !pane.comparisons.is_empty()
            || !pane.findings.is_empty() && (id == 0 || gizmos.labels)
        {
            super::evidence::overlay(id, m.prefs.ui_scale(), size, pane, p, occupied, cx)
        } else {
            None
        };
        let mut scene = div()
            .relative()
            .flex()
            .flex_1()
            .min_h_0()
            .min_w_0()
            .items_center()
            .justify_center()
            .bg(p.deep)
            .overflow_hidden()
            .child(
                canvas(
                    move |bounds, window, _| {
                        if measurement.replace(bounds).size != bounds.size {
                            window.request_animation_frame();
                        }
                    },
                    |_, _, _, _| {},
                )
                .absolute()
                .inset_0()
                .size_full(),
            );
        let render_error = pane.gpu.error.as_ref().map(|error| {
            div()
                .absolute()
                .p_4()
                .bg(p.panel)
                .text_color(p.red)
                .child(error.clone())
        });
        if gizmos.particles {
            if let (Some(cloud), Some(frame)) = (&pane.cloud, &pane.gpu.picking) {
                image = image.child(cloud.overlay(frame.view_proj, p, size));
            }
        }
        let cube_hover = pane.cube_hover;
        let replay = m.replay(id).unwrap();
        let show_statistics = replay.show_statistics;
        let cube = gizmos.cube.then(|| replay.cube(p, cube_hover));
        if show_statistics {
            let sim = m.field.tabs.iter().find_map(|tab| match &tab.source {
                Source::Simulation(sim) if tab.id == id && sim.running() => Some(sim.as_ref()),
                _ => None,
            });
            scene = scene.child(statistics::overlay(&pane.gpu, sim, p));
        }
        let matrix = pane.matrix;
        if id == 0 {
            let rect = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(size[0], size[1]));
            pane.strings = Rc::new(
                matrix
                    .map(|matrix| {
                        m.string_traces(matrix, rect, robot_focus.is_some(), string.as_ref())
                    })
                    .unwrap_or_default(),
            );
            pane.hovered_string = pane
                .local_pos(w.mouse_position())
                .and_then(|pt| pane.strings.hit(pt))
                .map(str::to_owned);
        }
        image = image.children(field_controls).children(evidence);
        if let Some(matrix) = matrix.filter(|_| id == 0) {
            let rect = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(size[0], size[1]));
            image = self.overlay_markers(image, matrix, rect, p, cx);
        }
        scene = scene
            .child(self.gestures(id, &focus, cx))
            .child(image)
            .children(render_error);
        let brain_overlay = (id != 0)
            .then(|| {
                self.brain_corner_overlay(id, (pane_size[0], pane_size[1]), w.scale_factor(), p, cx)
            })
            .flatten();
        let brain_dragging = self.brain.dragging.is_some() || self.brain.resizing.is_some();
        let bars = self.competition_bars(id, p, w, cx);
        let mut body = div()
            .flex()
            .flex_col()
            .flex_1()
            .min_w_0()
            .min_h_0()
            .overflow_hidden()
            .children(bars)
            .child(
                scene
                    .when(brain_dragging, |el| {
                        el.on_mouse_move(cx.listener(|hub, e: &MouseMoveEvent, _, cx| {
                            if e.dragging() {
                                if hub.handle_brain_pointer_move(e.position) {
                                    cx.notify();
                                }
                            } else {
                                hub.stop_brain_pointer_drag();
                                cx.notify();
                            }
                        }))
                        .on_mouse_up(
                            MouseButton::Left,
                            cx.listener(|hub, _, _, cx| {
                                hub.stop_brain_pointer_drag();
                                cx.notify();
                            }),
                        )
                        .on_mouse_up_out(
                            MouseButton::Left,
                            cx.listener(|hub, _, _, cx| {
                                hub.stop_brain_pointer_drag();
                                cx.notify();
                            }),
                        )
                    })
                    .when_some(scoreboard, |el, bar| {
                        el.child(
                            div()
                                .absolute()
                                .top_2()
                                .when_else(
                                    available < scoreboard_width + 2. * toolbar_width,
                                    |el| el.left_2(),
                                    |el| el.left_0().right_0().justify_center(),
                                )
                                .flex()
                                .child(bar),
                        )
                    })
                    .when_some(brain_overlay, |el, overlay| el.child(overlay))
                    .child(
                        div()
                            .absolute()
                            .when_else(
                                stack_tools,
                                |el| el.top(crate::theme::ui_px(68.)),
                                |el| el.top_2(),
                            )
                            .right_2()
                            .flex()
                            .flex_col()
                            .items_end()
                            .gap_1()
                            .child(tools)
                            .when_some(cube, |el, cube| el.child(self.cube(id, cube, cx))),
                    ),
            );
        if let Some((duration, live)) =
            telemetry.filter(|_| self.driver_id() != Some(id) && !self.model.field.hide_timeline)
        {
            body = body.child(self.transport(id, duration, live, p, cx));
        }
        body
    }
}
