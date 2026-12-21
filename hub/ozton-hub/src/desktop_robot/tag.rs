//! Robot-mounted AprilTag shared through the project's saved metadata.
use eframe::egui as eg;
use ozton_analysis::project::RobotTag;

use crate::theme;

pub(super) fn ui(ui: &mut eg::Ui, tag: &mut Option<RobotTag>) -> bool {
    ui.heading("Robot AprilTag");
    let mut enabled = tag.is_some();
    let mut changed = ui
        .checkbox(&mut enabled, "Use a chassis tag for camera tracking")
        .changed();
    if changed {
        *tag = enabled.then_some(RobotTag {
            id: 200,
            size_m: 0.0,
            height_m: 0.0,
            right_m: 0.0,
            forward_m: 0.0,
            top_yaw_rad: 0.0,
        });
    }
    let Some(tag) = tag else { return changed };
    ui.small("Measure a flat tag36h11 from the field floor and the robot tracking origin.");
    eg::Grid::new("robot_tag_mount").show(ui, |ui| {
        ui.label("Tag ID");
        changed |= ui
            .add(eg::DragValue::new(&mut tag.id).range(200..=255))
            .changed();
        ui.end_row();
        for (label, value) in [
            ("Black square side", &mut tag.size_m),
            ("Tag plane height", &mut tag.height_m),
            ("Right offset", &mut tag.right_m),
            ("Forward offset", &mut tag.forward_m),
        ] {
            ui.label(label);
            let mut mm = *value * 1000.0;
            if ui
                .add(eg::DragValue::new(&mut mm).speed(0.5).suffix(" mm"))
                .changed()
            {
                *value = mm / 1000.0;
                changed = true;
            }
            ui.end_row();
        }
        ui.label("Tag top CCW from forward");
        let mut degrees = tag.top_yaw_rad.to_degrees();
        if ui
            .add(eg::DragValue::new(&mut degrees).speed(0.1).suffix("°"))
            .changed()
        {
            tag.top_yaw_rad = degrees.to_radians();
            changed = true;
        }
        ui.end_row();
    });
    if let Err(error) = tag.validate() {
        ui.colored_label(theme::Palette::from_ui(ui).red, error);
    }
    changed
}

pub(super) fn paint(ui: &eg::Ui, rect: eg::Rect, matrix: glam::Mat4, tag: RobotTag) {
    let yaw = tag.top_yaw_rad as f32;
    let (sin, cos) = yaw.sin_cos();
    let half = tag.size_m as f32 * 0.5;
    let center = crate::scene::ground(
        tag.right_m as f32,
        tag.forward_m as f32,
        tag.height_m as f32,
    );
    let top = crate::scene::ground(-sin * half, cos * half, 0.0);
    let right = crate::scene::ground(cos * half, sin * half, 0.0);
    let project = |point| super::preview::project_point(matrix, rect, point).map(|(pos, _)| pos);
    let points: Option<Vec<_>> = [
        center + top - right,
        center + top + right,
        center - top + right,
        center - top - right,
    ]
    .into_iter()
    .map(project)
    .collect();
    if let (Some(points), Some(label)) = (points, project(center + top)) {
        let palette = theme::Palette::from_ui(ui);
        let painter = ui.painter().with_clip_rect(rect);
        let stroke = eg::Stroke::new(1.5_f32, palette.yellow);
        painter.add(eg::Shape::closed_line(points, stroke));
        painter.text(
            label,
            eg::Align2::CENTER_BOTTOM,
            format!("Tag {}", tag.id),
            eg::FontId::proportional(11.0),
            palette.yellow,
        );
    }
}

#[cfg(test)]
mod tests {
    use ozton_analysis::project::{metadata_value, Project};

    use super::*;

    #[test]
    fn tag_metadata_round_trips_with_robot_yaml_and_remains_optional() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("ozton.json");
        let robot = ozton_robot::Robot::draft("Test".into());
        std::fs::write(
            ozton_robot::source_path(root.path()),
            robot.to_yaml().unwrap(),
        )
        .unwrap();
        let mut project = Project::new("Test".into());

        let old_metadata = metadata_value(&project, &path).unwrap();
        assert!(old_metadata.get("robot_tag").is_none());
        assert!(serde_json::from_value::<Project>(old_metadata)
            .unwrap()
            .robot_tag
            .is_none());

        project.robot_tag = Some(RobotTag {
            id: 223,
            size_m: 0.10,
            height_m: 0.25,
            right_m: -0.02,
            forward_m: 0.03,
            top_yaw_rad: 1.57,
        });
        let saved = metadata_value(&project, &path).unwrap();
        std::fs::write(&path, serde_json::to_vec(&saved).unwrap()).unwrap();
        assert_eq!(
            ozton_analysis::project::load(&path).unwrap().robot_tag,
            project.robot_tag
        );
    }
}
