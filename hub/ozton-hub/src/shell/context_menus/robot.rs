//! Target-aware context menus for the 3D Robot Setup viewport (`id == 0`).

use gpui::{Pixels, Point};

use super::{command, header, hit_test::RobotHitTarget, toggle_command, MenuItem};
use crate::{
    app::keybindings::ShortcutAction,
    models::robot::tags::DEFAULT_SIZE_M,
    shell::{
        commands::{CameraCommand, Command},
        Hub,
    },
    ui::context_menu::MenuItem as UiMenuItem,
    workspaces::robot::{PickedCadPart, RobotSection, RobotSelection},
};

pub(super) fn build_robot_viewport_menu(
    target: RobotHitTarget,
    preview_field: bool,
    ortho: bool,
    has_project: bool,
) -> Vec<MenuItem> {
    match target {
        RobotHitTarget::CadPart { part, surface_hit } => {
            let label = part.label.clone();
            let height = surface_hit.map(|p| f64::from(p.y));
            vec![
                header(label),
                command(
                    "Select & Edit Part",
                    Some("edit"),
                    None,
                    Command::SelectCadPart(std::rc::Rc::new(part.clone())),
                ),
                command(
                    "Fit AprilTags to face",
                    Some("tag"),
                    None,
                    Command::FitAprilTags(part.occurrence, height.unwrap_or_default()),
                )
                .enabled(has_project && height.is_some()),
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
            UiMenuItem::Submenu("Add", super::robot_add::add_items()),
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
            self.model.preview_geometry.robot()?.pick_geometry(
                glam::Mat4::IDENTITY,
                origin,
                step,
                self.model.robot_focus().as_ref(),
            )
        });
        use crate::models::robot::RobotGeometryHit;
        let picked = match picked {
            Some(RobotGeometryHit::Cad(picked)) => picked,
            Some(RobotGeometryHit::RubberBand { id, legacy }) => {
                return RobotHitTarget::RubberBand { id, legacy };
            }
            None => return RobotHitTarget::EmptySpace,
        };
        let part = PickedCadPart::from_hit(self.model.sim_config.bundle(), picked);
        RobotHitTarget::CadPart {
            part,
            surface_hit: pane.picked_surface(pos),
        }
    }

    pub(crate) fn fit_apriltags(&mut self, path: &[String], height: f64) {
        self.place_apriltags(Some((path, height)));
    }

    pub(crate) fn place_apriltags(&mut self, face: Option<(&[String], f64)>) {
        if self.model.deployment.busy()
            || self.model.sim_config.importing()
            || self.model.description.editing_device()
        {
            return;
        }
        let Some(project) = &mut self.model.project else {
            return;
        };
        let (Some(robot), Some(bundle)) = (
            self.model.preview_geometry.robot(),
            self.model.sim_config.bundle(),
        ) else {
            self.model
                .fail("Load a robot CAD model before placing AprilTags.");
            return;
        };
        let mut tags = project.all_robot_tags();
        let idx = tags.len();
        let size = self.model.robot_ui.tag_size_m.unwrap_or(DEFAULT_SIZE_M);
        let count = self.model.robot_ui.tag_count.unwrap_or(1);
        let added = match robot.fit_tags(bundle, face, count, size, &tags) {
            Ok(items) => items,
            Err(e) => {
                self.model.fail(e);
                return;
            }
        };
        let count = added.len();
        tags.extend(added);
        project.set_robot_tags(tags);
        self.model.dirty = true;
        self.model.robot_ui.clear_modes();
        self.model.robot_ui.set_section(RobotSection::AprilTags);
        self.model.robot_ui.active_tag_index = idx;
        self.model.robot_ui.selection = Some(RobotSelection::AprilTag(idx));
        self.model.field.inspector_open = Some(true);
        if let Some(view) = self.views.get_mut(&0) {
            view.dirty = true;
        }
        let noun = if count == 1 { "AprilTag" } else { "AprilTags" };
        self.model.succeed(format!("Placed {count} {noun}"));
    }
}
