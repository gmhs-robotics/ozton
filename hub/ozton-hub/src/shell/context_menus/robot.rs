//! Target-aware context menus for the 3D Robot Setup viewport (`id == 0`).

use gpui::{Pixels, Point};
use ozton_analysis::project::RobotTag;

use super::{command, header, hit_test::RobotHitTarget, toggle_command, MenuItem};
use crate::{
    app::keybindings::ShortcutAction,
    shell::{
        commands::{CameraCommand, Command},
        Hub,
    },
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
            let tag_pos = surface_hit.map_or(part.center_drivetrain_m, |hit| {
                [
                    f64::from(hit.x),
                    f64::from(-hit.z),
                    f64::from(hit.y).max(0.005),
                ]
            });
            vec![
                header(label),
                command(
                    "Select & Edit Part",
                    Some("edit"),
                    None,
                    Command::SelectCadPart(std::rc::Rc::new(part)),
                ),
                command(
                    "Place AprilTag Here",
                    Some("tag"),
                    None,
                    Command::PlaceAprilTag(tag_pos),
                )
                .enabled(has_project),
                UiMenuItem::Separator,
                command(
                    "Fit View",
                    Some("corner"),
                    Some(ShortcutAction::FitView),
                    Command::Camera(0, CameraCommand::Fit),
                ),
                command(
                    "Reset Camera",
                    Some("refresh"),
                    Some(ShortcutAction::ResetCamera),
                    Command::Camera(0, CameraCommand::Reset),
                ),
            ]
        }
        RobotHitTarget::RubberBand { id, legacy } => vec![
            header(id.clone()),
            command(
                "Edit Rubber Band",
                Some("edit"),
                None,
                Command::SelectRubberBand(id, legacy),
            ),
        ],
        RobotHitTarget::EmptySpace => vec![
            header("ROBOT VIEWPORT"),
            toggle_command(
                "Show Field Perimeter",
                preview_field,
                Command::ToggleRobotField,
            ),
            command(
                if ortho {
                    "Switch to Perspective"
                } else {
                    "Switch to Orthographic"
                },
                Some(if ortho { "perspective" } else { "ortho" }),
                None,
                Command::Camera(0, CameraCommand::ToggleOrthographic),
            ),
            UiMenuItem::Separator,
            command(
                "Fit View",
                Some("corner"),
                Some(ShortcutAction::FitView),
                Command::Camera(0, CameraCommand::Fit),
            ),
            command(
                "Reset Camera",
                Some("refresh"),
                Some(ShortcutAction::ResetCamera),
                Command::Camera(0, CameraCommand::Reset),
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

    pub(crate) fn hit_test_robot_viewport(&self, pos: Option<Point<Pixels>>) -> RobotHitTarget {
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
                .pick_geometry(glam::Mat4::IDENTITY, origin, step)
        });
        use crate::models::robot::RobotGeometryHit;
        let picked = match picked {
            Some(RobotGeometryHit::Cad(picked)) => picked,
            Some(RobotGeometryHit::RubberBand { id, legacy }) => {
                return RobotHitTarget::RubberBand { id, legacy };
            }
            None => return RobotHitTarget::EmptySpace,
        };
        let wheel = self
            .model
            .sim_config
            .bundle()
            .filter(|_| matches!(picked.detected_kind, "Wheel" | "Unidentified"))
            .and_then(|bundle| {
                crate::workspaces::robot::object::wheel_at(bundle, &picked.occurrence)
            });
        let body_id = picked.body_id.unwrap_or_else(|| {
            self.model
                .sim_config
                .bundle()
                .and_then(|b| b.constraints.chassis_id().map(str::to_owned))
                .unwrap_or_else(|| "chassis".into())
        });
        let part = PickedCadPart {
            detected_kind: picked.detected_kind,
            occurrence: wheel.map_or(picked.occurrence, |wheel| wheel.occurrence.clone()),
            label: wheel.map_or(picked.label, |wheel| {
                ozton_sim_onshape::vex_catalog::part_label(&wheel.name)
            }),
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

    pub(in crate::shell) fn place_apriltag_at(&mut self, [right_m, forward_m, height_m]: [f64; 3]) {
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
