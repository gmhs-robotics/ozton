//! Orthographic views recorded through the same asynchronous GPU worker as Field.
use ozton_sim_core::{engineering::loader, games::override_game::loaders::Status};

use super::{
    super::{
        override_game::{self, DropPlan},
        Sim,
    },
    *,
};
use crate::{
    desktop_geometry::Geometry,
    render3d::*,
    scene::{self, FieldLayout},
};

#[derive(PartialEq)]
struct Revision {
    geometry: (String, bool),
    pose: [f32; 3],
    layout: FieldLayout,
    west: bool,
    plan: Option<DropPlan>,
    isolated_stack: bool,
}

#[derive(Default)]
pub struct Preview {
    pub west: bool,
    pub top: Viewport,
    pub side: Viewport,
    revision: Option<Revision>,
    half: [f32; 2],
    pub origin: [f32; 2],
    pub span: f32,
    pub start: bool,
    pub stack_loader: bool,
    pub piece: usize,
    pub drawing: bool,
    pub stroke: bool,
    pub handle: Option<usize>,
}

impl Editor {
    fn preview_plan(&self) -> Option<DropPlan> {
        let find = |id: &str| self.nodes().iter().find(|n| n.id == id);
        let mut n = find(&self.selected)?;
        if matches!(n.op, Op::Curve { .. }) {
            if let Some(action) = self.nodes().iter().find(|a| {
                matches!(a.op, Op::Action { .. }) && a.inputs.get(2) == Some(&self.selected)
            }) {
                n = action;
            }
        }
        if matches!(n.op, Op::Action { .. }) {
            let Some(input) = n.inputs.get(1).and_then(|id| find(id)) else {
                return serde_json::from_value(override_game::default_item(self.preview.west)).ok();
            };
            n = input;
            // The first linked stack is released first.
            for _ in 0..self.nodes().len() {
                let Some(prev) = n.inputs.first().and_then(|id| find(id)) else {
                    break;
                };
                n = prev;
            }
        }
        let item = match &n.op {
            Op::Stack { item } => item.clone(),
            Op::Sequence { items, .. } => items
                .get(self.preview.piece)
                .or_else(|| items.first())?
                .clone(),
            Op::Curve { .. } => override_game::default_item(self.preview.west),
            _ => return None,
        };
        serde_json::from_value(item).ok()
    }

    pub fn render_preview(
        &mut self,
        geometry: &Geometry,
        sim: Option<&Sim>,
        scenes: &mut Scenes,
        ui: &mut Form,
    ) {
        let layout = sim.map_or_else(
            || crate::sim_events::field_layout(self.layout().id).unwrap_or(FieldLayout::Match),
            Sim::field_layout,
        );
        let west = sim.map_or_else(
            || layout == FieldLayout::Skills || self.route.to_ascii_lowercase().contains("red"),
            Sim::west_loader,
        );
        self.preview.west = west;
        let pose = sim.map_or_else(
            || {
                self.starts.get(&self.route).map_or([0.; 3], |s| {
                    [s.x_m as f32, s.y_m as f32, s.heading_rad as f32]
                })
            },
            |s| {
                s.view()
                    .filter(|_| s.running())
                    .and_then(|v| {
                        let session = v.live_scene.as_ref().unwrap_or(&v.session);
                        ozton_scene::simulation::sim_truth_at(session, f64::MAX)
                    })
                    .map_or_else(
                        || s.start_pose().map(|v| v as f32),
                        |t| [t.pose.x, t.pose.y, t.pose.heading],
                    )
            },
        );
        let (key, ready) = geometry.revision();
        let revision = Revision {
            geometry: (key.into(), ready),
            pose,
            layout,
            west,
            plan: self.preview_plan(),
            isolated_stack: self.selected_stack() && !self.preview.stack_loader,
        };
        let preview = &mut self.preview;
        let Some((_, field)) = &self.field else {
            return;
        };
        let Some(assets) = &geometry.assets else {
            return;
        };
        let [hw, hh] = field.half_extents_m.map(|v| v as f32);
        preview.half = [hw, hh];
        if preview.revision.as_ref() != Some(&revision)
            && !preview.top.pending()
            && !preview.side.pending()
        {
            let effects = || Effects {
                detail: true,
                ..Default::default()
            };
            let robot = || scene::draw_live_robot(pose, &geometry.cfg, geometry.robot());
            let camera = Camera3D {
                position: Vec3::Y * 5.,
                target: Vec3::ZERO,
                up: -Vec3::Z,
                projection: Projection::Orthographics,
                fovy: hh * 2.,
                aspect: Some(hw / hh),
                ..Default::default()
            };
            preview
                .top
                .submit(scenes, u64::MAX, [576; 2], 1., ui.p.deep, || {
                    set_camera(&camera, effects());
                    scene::draw_field(&geometry.cfg, assets, layout);
                    robot();
                });
            if let Some(plan) = revision.plan {
                let release = plan.raised_preview(west, field.wall_height_m);
                let pieces = release
                    .pieces
                    .iter()
                    .enumerate()
                    .map(|(i, p)| scene::DynamicPiece::from_spec(i, p))
                    .collect::<Vec<_>>();
                if revision.isolated_stack && !pieces.is_empty() {
                    preview.stack_scene(scenes, assets, &pieces, ui.p.deep);
                } else if let Some(piece) = pieces.first() {
                    let inward = if west { 1. } else { -1. };
                    let span = (piece.z_m + 0.2).max(0.72);
                    let target =
                        scene::ground(piece.x_m + inward * span * 0.20, piece.y_m, span * 0.46);
                    preview.origin = [0.30, 0.96 - piece.z_m / span];
                    preview.span = span;
                    // Clip away the near half of the field, just in front of the load.
                    let side = Camera3D {
                        position: target + Vec3::Z * inward * 2.,
                        target,
                        up: Vec3::Y,
                        projection: Projection::Orthographics,
                        fovy: span,
                        aspect: Some(1.),
                        z_near: 2. - loader::HALF_WIDTH as f32,
                        z_far: 2. + span,
                        ..Default::default()
                    };
                    let score = ozton_sim_core::ScoreBreakdown {
                        loaders: Some(Status {
                            heights_m: [loader::STROKE; 4],
                            controls: None,
                        }),
                        ..Default::default()
                    };
                    preview
                        .side
                        .submit(scenes, u64::MAX - 1, [576; 2], 1., ui.p.deep, || {
                            set_camera(&side, effects());
                            assets.draw_field_dynamic(&pieces);
                            assets.draw_bars(Some(&score));
                            robot();
                        });
                }
            }
            preview.revision = Some(revision);
        }
        if preview.top.pending() || preview.side.pending() {
            ui.window.request_animation_frame();
        }
        if let Some(e) = preview.top.error.as_ref().or(preview.side.error.as_ref()) {
            ui.colored_label(ui.p.danger, e)
        }
    }
}

mod controls;
mod stack;
