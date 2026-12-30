//! Separate Onshape Origin `(0, 0, 0)` reference vs. editable Drivetrain Origin inspector.

use ozton_onshape_import::vex_catalog::part_label;
use ozton_robot_model::RobotCadBundle;

use crate::{
    theme::Palette,
    ui::form::units::{AngleUnit, LengthUnit},
    Form,
};

pub(super) fn show(
    ui: &mut Form,
    bundle: &mut RobotCadBundle,
    p: Palette,
    resolved: Option<&std::collections::BTreeSet<Vec<String>>>,
) -> bool {
    let mut edited = false;
    let auto = bundle.wheel_origin();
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
    });
    let mut selected = resolved.cloned().unwrap_or_else(|| {
        bundle
            .drive_wheels()
            .map(|w| w.occurrence.clone())
            .collect()
    });
    ui.panel(|ui| {
        let manual = bundle.overrides.drive_wheels.is_some();
        let count = selected.len();
        let left = bundle
            .constraints
            .wheels
            .iter()
            .filter(|w| selected.contains(&w.occurrence))
            .filter(|w| active.point_to_drivetrain(w.center_onshape_m)[0] < 0.)
            .count();
        ui.strong(format!("Drive wheels · {count}"));
        ui.weak(format!(
            "{} · {left} left · {} right",
            if manual { "Manual" } else { "Auto" },
            count - left
        ));
        if manual && ui.button("Auto-detect wheels") {
            bundle.overrides.drive_wheels = None;
            edited = true;
        }
        ui.menu("Choose drive wheels", |ui| {
            for (i, w) in bundle.constraints.wheels.iter().enumerate() {
                let chosen = selected.contains(&w.occurrence);
                let [x, y, _] = active.point_to_drivetrain(w.center_onshape_m);
                let label = format!(
                    "{} · {} · X {:+.1} Y {:+.1} in",
                    i + 1,
                    part_label(&w.name),
                    x / 0.0254,
                    y / 0.0254
                );
                if ui.action(!chosen || selected.len() > 1, chosen, label) {
                    if chosen {
                        selected.remove(&w.occurrence);
                    } else {
                        selected.insert(w.occurrence.clone());
                    }
                    bundle.overrides.drive_wheels = Some(selected.clone());
                    edited = true;
                }
            }
        });
    });
    edited
}
