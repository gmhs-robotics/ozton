//! Robot-mounted AprilTag shared through the project's saved metadata.
use ozton_analysis::project::RobotTag;

use crate::Form;

pub(super) fn ui(ui: &mut Form, tag: &mut Option<RobotTag>) -> bool {
    ui.heading("Robot AprilTag");
    let mut enabled = tag.is_some();
    let mut changed = ui.toggle(&mut enabled, "Use a chassis tag for camera tracking");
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
    ui.weak("Measure a flat tag36h11 from the field floor and the robot tracking origin.");
    ui.table("robot_tag_mount", |ui| {
        ui.label("Tag ID");
        changed |= ui.number(&mut tag.id, Some(200..=255), "");
        ui.end_row();
        for (label, value) in [
            ("Black square side", &mut tag.size_m),
            ("Tag plane height", &mut tag.height_m),
            ("Right offset", &mut tag.right_m),
            ("Forward offset", &mut tag.forward_m),
        ] {
            ui.label(label);
            let mut mm = *value * 1000.0;
            if ui.number(&mut mm, None, " mm") {
                *value = mm / 1000.0;
                changed = true;
            }
            ui.end_row();
        }
        ui.label("Tag top CCW from forward");
        let mut degrees = tag.top_yaw_rad.to_degrees();
        if ui.number(&mut degrees, None, "°") {
            tag.top_yaw_rad = degrees.to_radians();
            changed = true;
        }
        ui.end_row();
    });
    if let Err(error) = tag.validate() {
        ui.colored_label(ui.p.red, error);
    }
    changed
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
            ozton_sim_core::project_description_path(root.path()),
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
