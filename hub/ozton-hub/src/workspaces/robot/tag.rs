//! Robot-mounted AprilTags shared through saved project metadata and synced to iPhone companion.
use ozton_analysis::project::{Project, RobotTag};
use ozton_robot_model::{OztonConnectorKind, RobotCadBundle};

use super::state::{RobotInteraction, RobotSelection};
use crate::{
    models::robot::tags::{DEFAULT_SIZE_M, IDS, SIZES_M},
    shell::commands::Command,
    ui::form::units::{AngleUnit, LengthUnit},
    Form,
};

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
            "Fit tags to the model, then mount the printed tags in the same positions on your robot.".to_owned()
        } else {
            format!(
                "{} mounted tag{}. Save to share the layout with a paired iPhone.",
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
                if !b
                    .constraints
                    .bodies
                    .iter()
                    .any(|body| body.is_chassis && body.id == c.body_id)
                {
                    return None;
                }
                let tag = c.ozton_tag()?;
                if tag.kind != OztonConnectorKind::Tag {
                    return None;
                }
                let id = tag.apriltag_id()?;
                Some((id, b.connector_drivetrain_pos(c)))
            })
        })
        .collect();
    if !cad_tag_anchors.is_empty()
        && ui.button(format!(
            "Sync {} OZTON_TAG connector{} from CAD",
            cad_tag_anchors.len(),
            if cad_tag_anchors.len() == 1 { "" } else { "s" }
        ))
    {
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
                    side_mount: false,
                });
            }
        }
        changed = true;
    }

    let active = interaction.adding == Some(super::Addition::Tags);
    ui.panel(|ui| {
        ui.strong("Place AprilTags");
        ui.row(|ui| {
            ui.label("Tag count");
            ui.number(
                interaction.tag_count.get_or_insert(1),
                Some(1..=IDS.count()),
                "",
            );
        });
        ui.quantity_unit(
            "Black square side",
            interaction.tag_size_m.get_or_insert(DEFAULT_SIZE_M),
            LengthUnit::In,
            Some(SIZES_M),
        );
        ui.weak("Use flat top or outward-facing side surfaces on fixed parts. Rigid prints may overhang the mount.");
        ui.command_button(
            bundle.is_some(),
            false,
            "Place automatically",
            Command::PlaceAprilTags,
        );
        if ui.action(
            true,
            active,
            if active {
                "Cancel layout"
            } else {
                "Choose surface"
            },
        ) {
            interaction.clear_modes();
            if !active {
                interaction.adding = Some(super::Addition::Tags);
            }
        }
    });

    if !tags.is_empty() && !active {
        ui.menu(format!("Mounted tags · {}", tags.len()), |ui| {
            for (idx, tag) in tags.iter().enumerate() {
                let selected = interaction.selection == Some(RobotSelection::AprilTag(idx));
                if ui.action(true, selected, format!("Tag #{}", tag.id)) {
                    interaction.active_tag_index = idx;
                    interaction.selection = Some(RobotSelection::AprilTag(idx));
                }
            }
        });
    }
    if active
        || interaction.active_tag_index >= tags.len()
        || interaction.selection != Some(RobotSelection::AprilTag(interaction.active_tag_index))
    {
        if changed {
            project.set_robot_tags(tags);
        }
        return changed;
    }

    let idx = interaction.active_tag_index;
    let mut remove_active = false;
    ui.scope(("apriltag", idx), |ui| {
        ui.panel(|ui| {
            let tag = &mut tags[idx];
            ui.row(|ui| {
                ui.strong(format!("tag36h11 #{}", tag.id));
            });

            // Unified (X, Y, Z) coordinate input with shared length unit
            let mut pos = [tag.right_m, tag.forward_m, tag.height_m];
            if ui.vec3_meters(
                "Position from origin (X, Y, Z)",
                &mut pos,
                ["X", "Y", "Z"],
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
                Some(SIZES_M),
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

            changed |= ui.toggle(&mut tag.side_mount, "Vertical side mount");
            // Dimensioned yaw + quick 90° rotate buttons
            if ui.quantity_unit(
                if tag.side_mount {
                    "Side yaw (CCW)"
                } else {
                    "Top yaw (CCW)"
                },
                &mut tag.top_yaw_rad,
                AngleUnit::Deg,
                None,
            ) {
                changed = true;
            }
            ui.row(|ui| {
                if ui.button("-90°") {
                    tag.top_yaw_rad = wrap_pi(tag.top_yaw_rad - std::f64::consts::FRAC_PI_2);
                    changed = true;
                }
                if ui.button(if tag.side_mount {
                    "0° (Rear)"
                } else {
                    "0° (Fwd)"
                }) {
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
        interaction.clear_selection();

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
