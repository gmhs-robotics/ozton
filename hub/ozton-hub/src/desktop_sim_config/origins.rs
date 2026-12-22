//! Separate Onshape Origin `(0, 0, 0)` reference vs. editable Drivetrain Origin inspector.

use eframe::egui as eg;
use ozton_sim_core::RobotCadBundle;

use super::compact_cad_label;
use crate::theme::Palette;

pub(super) fn show(ui: &mut eg::Ui, bundle: &mut RobotCadBundle, p: Palette) -> bool {
    let mut edited = false;
    eg::CollapsingHeader::new("Coordinate Origins (Onshape vs. Drivetrain)")
        .default_open(false)
        .show(ui, |ui| {
            let auto = bundle.constraints.default_drivetrain_origin;
            let mut active = bundle.effective_drivetrain_origin();
            let is_override = bundle.overrides.drivetrain_origin.is_some();

            ui.label(
                eg::RichText::new(
                    "Onshape origin (0, 0, 0) is strictly the CAD reference frame. Drivetrain origin is the robot's localization & kinematics frame.",
                )
                .small()
                .color(p.dim),
            );
            ui.horizontal(|ui| {
                ui.colored_label(
                    if is_override { p.yellow } else { p.green },
                    if is_override {
                        "Manual Drivetrain Origin Override"
                    } else {
                        "Auto Wheel-Center Drivetrain Origin"
                    },
                );
                if is_override && ui.small_button("Reset to Auto").clicked() {
                    bundle.overrides.drivetrain_origin = None;
                    active = auto;
                    edited = true;
                }
            });

            let mut origin_changed = false;
            eg::Grid::new("origins_grid")
                .spacing([12.0, 4.0])
                .show(ui, |ui| {
                    ui.label("Onshape Reference Origin");
                    ui.monospace("(0.000, 0.000, 0.000) m");
                    ui.end_row();

                    ui.label("Drivetrain Origin in Onshape (m)");
                    ui.horizontal(|ui| {
                        for (idx, axis) in ["X ", "Y ", "Z "].iter().enumerate() {
                            origin_changed |= ui
                                .add(
                                    eg::DragValue::new(&mut active.position_in_onshape_m[idx])
                                        .speed(0.001)
                                        .prefix(*axis)
                                        .suffix(" m")
                                        .fixed_decimals(4),
                                )
                                .changed();
                        }
                    });
                    ui.end_row();

                    ui.label("Drivetrain Yaw in Onshape");
                    let mut yaw_deg = active.yaw_in_onshape_rad.to_degrees();
                    if ui
                        .add(
                            eg::DragValue::new(&mut yaw_deg)
                                .speed(0.5)
                                .range(-180.0..=180.0)
                                .suffix(" °")
                                .fixed_decimals(2),
                        )
                        .changed()
                    {
                        active.yaw_in_onshape_rad = yaw_deg.to_radians();
                        origin_changed = true;
                    }
                    ui.end_row();
                });

            if origin_changed {
                active.manual_override = true;
                bundle.overrides.drivetrain_origin = Some(active);
                edited = true;
            }

            if !bundle.constraints.wheels.is_empty() {
                ui.add_space(4.0);
                ui.label(eg::RichText::new("Wheel Centers").strong().small());
                eg::Grid::new("wheel_coords_grid")
                    .striped(true)
                    .spacing([10.0, 3.0])
                    .show(ui, |ui| {
                        ui.strong("Wheel");
                        ui.strong("Onshape (m)");
                        ui.strong("Drivetrain (m)");
                        ui.end_row();
                        for wheel in &bundle.constraints.wheels {
                            let o = wheel.center_onshape_m;
                            let d = active.point_to_drivetrain(o);
                            ui.label(compact_cad_label(&wheel.name))
                                .on_hover_text(&wheel.name);
                            ui.monospace(format!("({:+.3}, {:+.3}, {:+.3})", o[0], o[1], o[2]));
                            ui.monospace(format!("({:+.3}, {:+.3}, {:+.3})", d[0], d[1], d[2]));
                            ui.end_row();
                        }
                    });
            }
        });
    edited
}
