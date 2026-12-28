//! Separate Onshape Origin `(0, 0, 0)` reference vs. editable Drivetrain Origin inspector.

use ozton_sim_core::RobotCadBundle;
use ozton_sim_onshape::vex_catalog::part_label;

use crate::{
    theme::Palette,
    ui::form::units::{AngleUnit, LengthUnit},
    Form,
};

pub(super) fn show(ui: &mut Form, bundle: &mut RobotCadBundle, p: Palette) -> bool {
    let mut edited = false;
    let auto = bundle.constraints.default_drivetrain_origin;
    let mut active = bundle.effective_drivetrain_origin();
    let is_override = bundle.overrides.drivetrain_origin.is_some();

    ui.panel(|ui| {
        ui.row(|ui| {
            ui.strong("Drivetrain origin (CAD)");
            ui.colored_label(
                if is_override { p.yellow } else { p.green },
                if is_override { "Manual" } else { "Auto" },
            );
            if is_override && ui.button("Reset") {
                bundle.overrides.drivetrain_origin = None;
                active = auto;
                edited = true;
            }
        });

        let mut origin_changed = false;
        origin_changed |= ui.vec3_meters(
            "Origin in Onshape frame (X, Y, Z)",
            &mut active.position_in_onshape_m,
            ["X", "Y", "Z"],
            LengthUnit::In,
        );
        origin_changed |= ui.quantity_unit(
            "Yaw in Onshape",
            &mut active.yaw_in_onshape_rad,
            AngleUnit::Deg,
            Some(-std::f64::consts::PI..=std::f64::consts::PI),
        );

        if origin_changed {
            active.manual_override = true;
            bundle.overrides.drivetrain_origin = Some(active);
            edited = true;
        }

        if !bundle.constraints.wheels.is_empty() {
            ui.section(
                format!("Wheel centers ({})", bundle.constraints.wheels.len()),
                false,
                |ui| {
                    for wheel in &bundle.constraints.wheels {
                        let d = active.point_to_drivetrain(wheel.center_onshape_m);
                        ui.row(|ui| {
                            ui.label(part_label(&wheel.name));
                            ui.monospace(format!(
                                "({:+.2}, {:+.2}, {:+.2}) in",
                                d[0] / 0.0254,
                                d[1] / 0.0254,
                                d[2] / 0.0254
                            ));
                        });
                    }
                },
            );
        }
    });
    edited
}
