use ozton_robot::DeviceKind;

use super::{Mount, Project};

/// Converts the robot physical description into viewer geometry and mounts.
pub fn apply_description(
    p: &mut Project,
    r: &ozton_robot::Robot,
) -> Result<(), crate::AnalysisError> {
    r.validate_model()?;
    let [w, l] = r.geometry.size();
    let [x, y] = r.geometry.center();
    if p.name.trim().is_empty() {
        p.name.clone_from(&r.name);
    }
    p.scene.robot_width_m = w as f32;
    p.scene.robot_length_m = l as f32;
    p.scene.robot_center_right_m = x as f32;
    p.scene.robot_center_forward_m = y as f32;
    if let Some(height) = r.geometry.height {
        p.scene.robot_height_m = height.metres() as f32;
    }
    p.geometry_measured = r.geometry.height.is_some();
    p.scene.clockwise_heading = false;
    p.scene.sensors.clear();
    p.ports.clear();

    let mut range_idx = 0usize;
    for (name, dev) in &r.devices {
        p.ports.insert(dev.port, dev.display_label(name));
        if dev.kind == DeviceKind::Distance {
            if let Some(mount) = dev.mount {
                let [rx, fy, uz] = mount.rebased_xyz(r.geometry.tracking_origin);
                p.scene.sensors.insert(
                    range_idx.to_string(),
                    Mount {
                        port: Some(dev.port),
                        right_m: rx as f32,
                        forward_m: fy as f32,
                        height_m: uz as f32,
                        bearing_deg: mount.yaw.degrees() as f32,
                    },
                );
                range_idx += 1;
            }
        }
    }
    p.scene.validate()?;
    Ok(())
}

#[test]
fn robot_refresh_preserves_project_identity() {
    let mut project = Project::new("Competition".into());
    let robot = ozton_robot::Robot::draft("Atlas".into());
    apply_description(&mut project, &robot).unwrap();
    let mut reopened: Project =
        serde_json::from_str(&serde_json::to_string(&project).unwrap()).unwrap();
    apply_description(&mut reopened, &robot).unwrap();
    assert_eq!(reopened.name, "Competition");
    reopened.name.clear();
    apply_description(&mut reopened, &robot).unwrap();
    assert_eq!(reopened.name, "Atlas");
}
