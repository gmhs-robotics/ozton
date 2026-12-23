//! Separate Onshape Origin `(0, 0, 0)` reference vs. editable Drivetrain Origin inspector.

use ozton_sim_core::RobotCadBundle;

use super::compact_cad_label;
use crate::{theme::Palette, Form};

pub(super) fn show(ui: &mut Form, bundle: &mut RobotCadBundle, p: Palette) -> bool {
    let mut edited = false;
    ui.section("Coordinate Origins (Onshape vs. Drivetrain)",false,|ui| {
            let auto = bundle.constraints.default_drivetrain_origin;
            let mut active = bundle.effective_drivetrain_origin();
            let is_override = bundle.overrides.drivetrain_origin.is_some();

            ui.label(
                "Onshape origin (0, 0, 0) is strictly the CAD reference frame. Drivetrain origin is the robot's localization & kinematics frame.",
            );
            ui.row(|ui| {
                ui.colored_label(
                    if is_override { p.yellow } else { p.green },
                    if is_override {
                        "Manual Drivetrain Origin Override"
                    } else {
                        "Auto Wheel-Center Drivetrain Origin"
                    },
                );
                if is_override && ui.button("Reset to Auto") {
                    bundle.overrides.drivetrain_origin = None;
                    active = auto;
                    edited = true;
                }
            });

            let mut origin_changed = false;
            ui.table("origins_grid",|ui| {
                    ui.label("Onshape Reference Origin");
                    ui.monospace("(0.000, 0.000, 0.000) m");
                    ui.end_row();

                    ui.label("Drivetrain Origin in Onshape (m)");
                    ui.row(|ui| {
                        for (idx, axis) in ["X ", "Y ", "Z "].iter().enumerate() {
                            ui.weak(axis);
                            origin_changed |= ui.number(&mut active.position_in_onshape_m[idx],None," m");
                        }
                    });
                    ui.end_row();

                    ui.label("Drivetrain Yaw in Onshape");
                    let mut yaw_deg = active.yaw_in_onshape_rad.to_degrees();
                    if ui.number(&mut yaw_deg,Some(-180.0..=180.0)," °")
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

                ui.label("Wheel Centers");
                ui.table("wheel_coords_grid",|ui| {
                        ui.strong("Wheel");
                        ui.strong("Onshape (m)");
                        ui.strong("Drivetrain (m)");
                        ui.end_row();
                        for wheel in &bundle.constraints.wheels {
                            let o = wheel.center_onshape_m;
                            let d = active.point_to_drivetrain(o);
                            ui.label(compact_cad_label(&wheel.name))
                                ;
                            ui.monospace(format!("({:+.3}, {:+.3}, {:+.3})", o[0], o[1], o[2]));
                            ui.monospace(format!("({:+.3}, {:+.3}, {:+.3})", d[0], d[1], d[2]));
                            ui.end_row();
                        }
                    });
            }
        });
    edited
}
