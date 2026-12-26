//! Target-aware context menus for the 3D Robot Setup viewport (`id == 0`).

use gpui::{Pixels, Point};
use ozton_analysis::project::RobotTag;

use super::{act, header, hit_test::RobotHitTarget, toggle, MenuItem};
use crate::{
    app::keybindings::ShortcutAction,
    shell::Hub,
    ui::context_menu::MenuItem as UiMenuItem,
    workspaces::robot::{PickedCadPart, RobotSection, RobotSelection},
};

fn next_free_tag_id(tags: &[RobotTag]) -> u32 {
    (200..=255)
        .find(|id| !tags.iter().any(|t| t.id == *id))
        .unwrap_or(200)
}

pub(super) fn build_robot_viewport_menu(
    target: RobotHitTarget,
    preview_field: bool,
    ortho: bool,
    has_project: bool,
) -> Vec<MenuItem> {
    match target {
        RobotHitTarget::CadPart { part, surface_hit } => {
            let label = part.label.clone();
            let part_for_edit = part.clone();
            let tag_pos = surface_hit.map_or(part.center_drivetrain_m, |hit| {
                [
                    f64::from(hit.x),
                    f64::from(-hit.z),
                    f64::from(hit.y).max(0.005),
                ]
            });
            vec![
                header(label),
                act(
                    "Select & Edit Part",
                    Some("edit"),
                    None,
                    move |hub, _, _| {
                        hub.inspect_robot_modification(RobotSelection::CadPart(
                            part_for_edit.clone(),
                        ));
                    },
                ),
                act(
                    "Place AprilTag Here",
                    Some("tag"),
                    None,
                    move |hub, _, _| {
                        hub.place_apriltag_at(tag_pos);
                    },
                )
                .enabled(has_project),
                UiMenuItem::Separator,
                act(
                    "Fit View",
                    Some("corner"),
                    Some(ShortcutAction::FitView),
                    |hub, _, _| {
                        hub.camera(0, |r, _, _| r.fit_view());
                    },
                ),
                act(
                    "Reset Camera",
                    Some("refresh"),
                    Some(ShortcutAction::ResetCamera),
                    |hub, _, _| {
                        hub.camera(0, |r, _, _| r.reset_camera());
                    },
                ),
            ]
        }
        RobotHitTarget::EmptySpace => vec![
            header("ROBOT VIEWPORT"),
            toggle("Show Field Perimeter", preview_field, |hub, _, _| {
                hub.model.preview_field ^= true;
                if let Some(view) = hub.views.get_mut(&0) {
                    view.dirty = true;
                }
            }),
            act(
                if ortho {
                    "Switch to Perspective"
                } else {
                    "Switch to Orthographic"
                },
                Some(if ortho { "perspective" } else { "ortho" }),
                None,
                |hub, _, _| {
                    hub.camera(0, |r, _, _| r.orthographic ^= true);
                },
            ),
            UiMenuItem::Separator,
            act(
                "Fit View",
                Some("corner"),
                Some(ShortcutAction::FitView),
                |hub, _, _| {
                    hub.camera(0, |r, _, _| r.fit_view());
                },
            ),
            act(
                "Reset Camera",
                Some("refresh"),
                Some(ShortcutAction::ResetCamera),
                |hub, _, _| {
                    hub.camera(0, |r, _, _| r.reset_camera());
                },
            ),
        ],
    }
}

impl Hub {
    pub(crate) fn robot_viewport_menu_items_at(&self, pos: Option<Point<Pixels>>) -> Vec<MenuItem> {
        let target = self.hit_test_robot_viewport(pos);
        build_robot_viewport_menu(
            target,
            self.model.preview_field,
            self.model.preview.orthographic,
            self.model.project.is_some(),
        )
    }

    fn hit_test_robot_viewport(&self, pos: Option<Point<Pixels>>) -> RobotHitTarget {
        let Some(pos) = pos else {
            return RobotHitTarget::EmptySpace;
        };
        let Some(pane) = self.views.get(&0) else {
            return RobotHitTarget::EmptySpace;
        };
        let picked = pane.pick_ray(pos).and_then(|(origin, step)| {
            self.model
                .preview_geometry
                .robot()?
                .pick_part(glam::Mat4::IDENTITY, origin, step)
        });
        let Some(picked) = picked else {
            return RobotHitTarget::EmptySpace;
        };
        let body_id = picked.body_id.unwrap_or_else(|| {
            self.model
                .sim_config
                .bundle()
                .and_then(|b| b.constraints.chassis_id().map(str::to_owned))
                .unwrap_or_else(|| "chassis".into())
        });
        let part = PickedCadPart {
            occurrence: picked.occurrence,
            label: picked.label,
            body_id,
            center_drivetrain_m: picked.center_drivetrain_m,
            volume_m3: picked.volume_m3,
            min_thickness_m: picked.min_thickness_m,
            planar_area_m2: picked.planar_area_m2,
        };
        RobotHitTarget::CadPart {
            part,
            surface_hit: pane.picked_surface(pos),
        }
    }

    fn place_apriltag_at(&mut self, [right_m, forward_m, height_m]: [f64; 3]) {
        let Some(project) = &mut self.model.project else {
            return;
        };
        let mut tags = project.all_robot_tags();
        let r = (right_m * 1000.0).round() / 1000.0;
        let f = (forward_m * 1000.0).round() / 1000.0;
        let h = (height_m.max(0.005) * 1000.0).round() / 1000.0;
        let (idx, placed_id) = if tags.is_empty() {
            let id = next_free_tag_id(&tags);
            tags.push(RobotTag {
                id,
                size_m: 0.1016,
                height_m: h,
                right_m: r,
                forward_m: f,
                top_yaw_rad: 0.0,
            });
            (0, id)
        } else {
            let idx = self.model.robot_ui.active_tag_index.min(tags.len() - 1);
            let tag = &mut tags[idx];
            tag.right_m = r;
            tag.forward_m = f;
            tag.height_m = h;
            (idx, tag.id)
        };
        project.set_robot_tags(tags);
        self.model.dirty = true;
        self.model.robot_ui.set_section(RobotSection::AprilTags);
        self.model.robot_ui.active_tag_index = idx;
        self.model.robot_ui.selection = Some(RobotSelection::AprilTag(idx));
        self.model.field.inspector_open = Some(true);
        if let Some(view) = self.views.get_mut(&0) {
            view.dirty = true;
        }
        self.model
            .succeed(format!("Placed AprilTag #{placed_id} on robot"));
    }
}
