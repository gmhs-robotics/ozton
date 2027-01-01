//! Orthographic views recorded through the same asynchronous GPU worker as Field.
use super::{super::Sim, *};
use crate::{
    geometry::Geometry,
    render3d::*,
    scene::{self, FieldLayout},
};

#[derive(PartialEq)]
struct Revision {
    geometry: (String, bool),
    pose: [f32; 3],
    layout: FieldLayout,
    west: bool,
    plan: Option<serde_json::Value>,
    isolated_item: bool,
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
    pub release_preview: bool,
    pub piece: usize,
    pub drawing: bool,
    pub stroke: bool,
    pub handle: Option<usize>,
}

impl Editor {
    fn preview_plan(&self) -> Option<serde_json::Value> {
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
                return Some((self.game.item_node()?.default_item)(self.preview.west));
            };
            n = input;
            // The first linked item is released first.
            for _ in 0..self.nodes().len() {
                let Some(prev) = n.inputs.first().and_then(|id| find(id)) else {
                    break;
                };
                n = prev;
            }
        }
        let item = match &n.op {
            Op::GameItem { item } => item.clone(),
            Op::Sequence { items, .. } => items
                .get(self.preview.piece)
                .or_else(|| items.first())?
                .clone(),
            Op::Curve { .. } => (self.game.item_node()?.default_item)(self.preview.west),
            _ => return None,
        };
        Some(item)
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
            || {
                self.game
                    .item_node()
                    .is_some_and(|node| (node.west_side)(self.layout().id, &self.route, None))
            },
            Sim::west_side,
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
            isolated_item: self.selected_item() && !self.preview.release_preview,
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
            let robot = || {
                scene::draw_live_robot(
                    pose,
                    &geometry.cfg,
                    geometry.robot(),
                    scene::Gizmos::simulation(),
                    None,
                )
            };
            let camera = Camera3D {
                position: Vec3::Y * 5.,
                target: Vec3::ZERO,
                up: -Vec3::Z,
                projection: Projection::Orthographics,
                fovy: hh * 2.,
                aspect: Some(hw / hh),
                ..Default::default()
            };
            preview.top.submit(
                scenes,
                u64::MAX,
                [hw, hh].map(|h| (h / hw.max(hh) * 576.).round() as u32),
                1.,
                ui.p.deep,
                || {
                    set_camera(&camera, effects());
                    scene::draw_field(&geometry.cfg, assets, layout);
                    robot();
                },
            );
            if let Some(release) = revision
                .plan
                .as_ref()
                .and_then(|plan| (self.game.item_node()?.preview)(plan, west, field.wall_height_m))
            {
                let pieces = release
                    .pieces
                    .iter()
                    .enumerate()
                    .map(|(i, p)| scene::DynamicPiece::from_spec(i, p))
                    .collect::<Vec<_>>();
                if revision.isolated_item && !pieces.is_empty() {
                    preview.item_scene(scenes, assets, &pieces, ui.p.deep);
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
                        z_near: 2. - release.clip_m,
                        z_far: 2. + span,
                        ..Default::default()
                    };
                    let score = release.score;
                    preview
                        .side
                        .submit(scenes, u64::MAX - 1, [576; 2], 1., ui.p.deep, || {
                            set_camera(&side, effects());
                            assets.draw_field_dynamic(&pieces);
                            assets.draw_moving(Some(&score));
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

mod item {
    use gpui::{div, prelude::*};

    use super::*;

    impl Editor {
        pub fn selected_item(&self) -> bool {
            self.nodes()
                .iter()
                .any(|node| node.id == self.selected && matches!(node.op, Op::GameItem { .. }))
        }
    }

    pub(in crate::sim::behaviors) fn edit_item(
        game: ozton_simulator::games::ProjectGame,
        preview: &mut Preview,
        ui: &mut Form,
        item: &mut serde_json::Value,
    ) {
        let Some(node) = game.item_node() else {
            return;
        };
        ui.row(|ui| {
            ui.choice(&mut preview.release_preview, false, node.label);
            ui.choice(&mut preview.release_preview, true, "Release");
        });
        if preview.release_preview {
            ui.weak("Release · inward →");
        }
        if let Some(error) = &preview.side.error {
            ui.colored_label(ui.p.danger, error);
        }
        if (node.validate)(item).is_ok() {
            let image = preview.side.image.as_ref();
            ui.push(
                div().flex().justify_center().child(
                    div()
                        .relative()
                        .size(crate::theme::ui_px(156.))
                        .flex_none()
                        .bg(ui.p.deep)
                        .when_some(image, |view, image| {
                            view.child(div().absolute().inset_0().child(image.element()))
                        }),
                ),
            );
        }
        (node.edit)(ui, item);
    }

    impl Preview {
        pub(super) fn item_scene(
            &mut self,
            scenes: &mut Scenes,
            assets: &crate::models::Assets,
            pieces: &[scene::DynamicPiece],
            background: gpui::Rgba,
        ) {
            let mut min = Vec3::splat(f32::INFINITY);
            let mut max = -min;
            for piece in pieces {
                let center = scene::ground(piece.x_m, piece.y_m, piece.z_m);
                min = min.min(center);
                max = max.max(center);
            }
            let target = (min + max) * 0.5;
            let camera = Camera3D {
                position: target + Vec3::Z,
                target,
                up: Vec3::Y,
                projection: Projection::Orthographics,
                fovy: (max - min).length() + 0.23,
                aspect: Some(1.),
                ..Default::default()
            };
            self.side
                .submit(scenes, u64::MAX - 1, [384; 2], 1., background, || {
                    set_camera(
                        &camera,
                        Effects {
                            detail: true,
                            ..Default::default()
                        },
                    );
                    assets.draw_field_dynamic(pieces);
                });
        }
    }
}
pub(super) use item::edit_item;

impl Preview {
    pub fn field_diagram(&self, ui: &mut Form) -> Option<[f32; 2]> {
        let [width, height] = self.half;
        let aspect = if width > 0. && height > 0. {
            width / height
        } else {
            1.
        };
        ui.diagram_aspect(&self.top, 272., aspect, vec![], vec![])
    }

    pub fn section(&self, ui: &mut Form) {
        ui.weak("Release · side section · inward →");
        ui.diagram(&self.side, 272., vec![], vec![]);
    }
    pub fn show_item(
        &self,
        game: ozton_simulator::games::ProjectGame,
        ui: &mut Form,
        item: &serde_json::Value,
    ) {
        let Some(node) = game.item_node() else { return };
        if let Err(error) = (node.validate)(item) {
            ui.colored_label(ui.p.danger, error)
        } else {
            self.section(ui)
        }
    }
    pub fn place(&self, ui: &mut Form, sim: &mut Sim) {
        ui.strong(format!("Field · {}", sim.route));
        let [_, _, heading] = sim.start_pose();
        ui.enabled(!sim.locked(), |ui| {
            if let Some([x, y]) = self.field_diagram(ui) {
                let [w, h] = self.half;
                sim.set_start_pose(
                    ((2. * x - 1.) * w) as f64,
                    ((1. - 2. * y) * h) as f64,
                    heading,
                );
            }
            ui.row(|ui| {
                if ui.button("↶ 15°") {
                    let [x, y, h] = sim.start_pose();
                    sim.set_start_pose(x, y, h + 15_f64.to_radians());
                }
                if ui.button("↷ 15°") {
                    let [x, y, h] = sim.start_pose();
                    sim.set_start_pose(x, y, h - 15_f64.to_radians());
                }
            });
        });
        ui.weak(if sim.locked() {
            "Start locked during a run."
        } else {
            "Drag to move the robot in the active simulation."
        })
    }
}
