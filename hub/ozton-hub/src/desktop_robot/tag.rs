//! Robot-mounted AprilTags shared through saved project metadata and synced to iPhone companion.
use ozton_analysis::project::{Project, RobotTag};
use ozton_sim_core::{OztonConnectorKind, RobotCadBundle};

use super::state::{RobotInteraction, RobotSelection};
use crate::{
    desktop_shell::form::units::{AngleUnit, LengthUnit},
    Form,
};

fn next_free_tag_id(tags: &[RobotTag]) -> u32 {
    (200..=255)
        .find(|id| !tags.iter().any(|t| t.id == *id))
        .unwrap_or(200)
}

pub(super) fn ui(
    ui: &mut Form,
    project: &mut Project,
    bundle: Option<&RobotCadBundle>,
    interaction: &mut RobotInteraction,
    companion_status: (bool, bool),
) -> bool {
    let mut tags = project.all_robot_tags();
    let mut changed = false;
    let p = ui.p;

    // Companion sync status banner
    let (listener_on, phone_connected) = companion_status;
    ui.panel(|ui| {
        ui.row(|ui| {
            let (status_label, status_col) = if phone_connected {
                ("iPhone synced", p.green)
            } else if listener_on {
                ("Companion ready · waiting for iPhone", p.accent)
            } else {
                ("Companion offline", p.dim)
            };
            ui.colored_label(status_col, status_label);
        });
        ui.weak(if tags.is_empty() {
            "Place AprilTags on your 3D robot first, match them up IRL, then scan with iPhone to lock robot pose.".to_owned()
        } else {
            format!(
                "{} tag{} published to paired iPhone when scanning the field.",
                tags.len(),
                if tags.len() == 1 { "" } else { "s" }
            )
        });
    });

    // Sync any `OZTON_TAG_<id>` mate connectors from Onshape CAD directly to AprilTags
    let cad_tag_anchors: Vec<(u32, [f64; 3])> = bundle
        .into_iter()
        .flat_map(|b| {
            b.constraints.connectors.iter().filter_map(move |c| {
                let tag = c.ozton_tag()?;
                if tag.kind != OztonConnectorKind::Tag {
                    return None;
                }
                let id = tag.apriltag_id()?;
                Some((id, b.connector_drivetrain_pos(c)))
            })
        })
        .collect();
    if !cad_tag_anchors.is_empty() {
        if ui.button(format!(
            "Sync {} OZTON_TAG connector{} from CAD",
            cad_tag_anchors.len(),
            if cad_tag_anchors.len() == 1 { "" } else { "s" }
        )) {
            for (tag_id, [r, f, z]) in cad_tag_anchors {
                if let Some(existing) = tags.iter_mut().find(|t| t.id == tag_id) {
                    existing.right_m = (r * 1000.0).round() / 1000.0;
                    existing.forward_m = (f * 1000.0).round() / 1000.0;
                    existing.height_m = (z.max(0.005) * 1000.0).round() / 1000.0;
                } else {
                    tags.push(RobotTag {
                        id: tag_id,
                        size_m: 0.1016,
                        height_m: (z.max(0.005) * 1000.0).round() / 1000.0,
                        right_m: (r * 1000.0).round() / 1000.0,
                        forward_m: (f * 1000.0).round() / 1000.0,
                        top_yaw_rad: 0.0,
                    });
                }
            }
            changed = true;
        }
    }

    // Tag list + Add / Place actions
    ui.row(|ui| {
        if ui.primary("+ Add AprilTag") {
            let id = next_free_tag_id(&tags);
            tags.push(RobotTag {
                id,
                size_m: 0.1016, // 4 in standard
                height_m: 0.25,
                right_m: 0.0,
                forward_m: 0.0,
                top_yaw_rad: 0.0,
            });
            interaction.active_tag_index = tags.len() - 1;
            interaction.selection = Some(RobotSelection::AprilTag(interaction.active_tag_index));
            interaction.placing_tag = true;
            changed = true;
        }
        if !tags.is_empty() {
            let place_label = if interaction.placing_tag {
                "Click robot to place…"
            } else {
                "Place on robot"
            };
            if ui.action(true, interaction.placing_tag, place_label) {
                interaction.placing_tag = !interaction.placing_tag;
            }
        }
    });

    if interaction.placing_tag {
        ui.colored_label(
            p.accent,
            "Click any top surface on the 3D robot to place the active tag.",
        );
    }

    if tags.is_empty() {
        interaction.placing_tag = false;
        if changed {
            project.set_robot_tags(tags);
        }
        return changed;
    }

    if interaction.active_tag_index >= tags.len() {
        interaction.active_tag_index = tags.len() - 1;
    }

    // Tag selector chips when multiple tags exist
    if tags.len() > 1 {
        ui.row(|ui| {
            for (idx, tag) in tags.iter().enumerate() {
                let active = idx == interaction.active_tag_index;
                if ui.action(true, active, format!("Tag #{}", tag.id)) {
                    interaction.active_tag_index = idx;
                    interaction.selection = Some(RobotSelection::AprilTag(idx));
                }
            }
        });
    }

    let idx = interaction.active_tag_index;
    let mut remove_active = false;
    ui.scope(("apriltag", idx), |ui| {
        ui.panel(|ui| {
            let tag = &mut tags[idx];
            ui.row(|ui| {
                ui.strong(format!("tag36h11 #{}", tag.id));
                ui.label("ID");
                if ui.number(&mut tag.id, Some(200..=255), "") {
                    changed = true;
                }
            });

            // Unified (R, F, Z) coordinate input with shared length unit
            let mut pos = [tag.right_m, tag.forward_m, tag.height_m];
            if ui.vec3_meters(
                "Position from origin (R, F, Z)",
                &mut pos,
                ["R", "F", "Z"],
                LengthUnit::In,
            ) {
                tag.right_m = pos[0];
                tag.forward_m = pos[1];
                tag.height_m = pos[2].max(0.0);
                changed = true;
            }

            // Dimensioned black-square size + quick presets
            if ui.quantity_unit(
                "Black square side",
                &mut tag.size_m,
                LengthUnit::In,
                Some(0.01..=0.50),
            ) {
                changed = true;
            }
            ui.row(|ui| {
                for (preset_label, meters) in [
                    ("2.5 in", 0.0635),
                    ("3 in", 0.0762),
                    ("4 in", 0.1016),
                    ("100 mm", 0.10),
                ] {
                    let active = (tag.size_m - meters).abs() < 0.0005;
                    if ui.action(true, active, preset_label) {
                        tag.size_m = meters;
                        changed = true;
                    }
                }
            });

            // Dimensioned yaw + quick 90° rotate buttons
            if ui.quantity_unit("Top yaw (CCW)", &mut tag.top_yaw_rad, AngleUnit::Deg, None) {
                changed = true;
            }
            ui.row(|ui| {
                if ui.button("-90°") {
                    tag.top_yaw_rad = wrap_pi(tag.top_yaw_rad - std::f64::consts::FRAC_PI_2);
                    changed = true;
                }
                if ui.button("0° (Fwd)") {
                    tag.top_yaw_rad = 0.0;
                    changed = true;
                }
                if ui.button("+90°") {
                    tag.top_yaw_rad = wrap_pi(tag.top_yaw_rad + std::f64::consts::FRAC_PI_2);
                    changed = true;
                }
                if ui.button("180°") {
                    tag.top_yaw_rad = std::f64::consts::PI;
                    changed = true;
                }
            });

            if let Err(error) = tag.validate() {
                ui.colored_label(p.red, error);
            }
            ui.separator();
            if ui.destructive("Remove tag") {
                remove_active = true;
            }
        });
    });

    if remove_active {
        tags.remove(idx);
        interaction.placing_tag = false;
        if interaction.active_tag_index >= tags.len() && !tags.is_empty() {
            interaction.active_tag_index = tags.len() - 1;
        }
        changed = true;
    }

    // Warn on duplicate tag IDs
    let mut seen = std::collections::BTreeSet::new();
    for tag in &tags {
        if !seen.insert(tag.id) {
            ui.colored_label(p.red, format!("Duplicate tag ID #{}", tag.id));
            break;
        }
    }

    if changed {
        project.set_robot_tags(tags);
    }
    changed
}

fn wrap_pi(rad: f64) -> f64 {
    let mut a =
        (rad + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
    if (a + std::f64::consts::PI).abs() < 1e-9 {
        a = std::f64::consts::PI;
    }
    a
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
            .all_robot_tags()
            .is_empty());

        let t1 = RobotTag {
            id: 223,
            size_m: 0.10,
            height_m: 0.25,
            right_m: -0.02,
            forward_m: 0.03,
            top_yaw_rad: 1.57,
        };
        let t2 = RobotTag {
            id: 224,
            size_m: 0.0762,
            height_m: 0.18,
            right_m: 0.08,
            forward_m: -0.05,
            top_yaw_rad: 0.0,
        };
        project.set_robot_tags(vec![t1, t2]);
        let saved = metadata_value(&project, &path).unwrap();
        std::fs::write(&path, serde_json::to_vec(&saved).unwrap()).unwrap();
        let loaded = ozton_analysis::project::load(&path).unwrap();
        assert_eq!(loaded.robot_tag, Some(t1));
        assert_eq!(loaded.all_robot_tags(), vec![t1, t2]);
    }
}
