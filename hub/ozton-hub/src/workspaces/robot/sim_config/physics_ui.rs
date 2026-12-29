//! Physics, real VEX/material mass mode & breakdown, and omniwheel roller friction parameters.

use ozton_robot_model::{MassMode, PhysicsParams, RobotCadBundle};

use crate::Form;

pub(super) fn show(ui: &mut Form, bundle: &mut RobotCadBundle) -> bool {
    let mut edited = false;
    ui.card_section("Mass & Physics", false, |ui| {
        let mb = &bundle.constraints.mass_breakdown;
        let prev_mode = bundle.overrides.mass_mode;
        ui.row(|ui| {
            ui.weak("Mass source");
            ui.menu(mass_mode_label(bundle.overrides.mass_mode), |ui| {
                ui.choice(
                    &mut bundle.overrides.mass_mode,
                    MassMode::VexAndOnshapeHybrid,
                    mass_mode_label(MassMode::VexAndOnshapeHybrid),
                );
                ui.choice(
                    &mut bundle.overrides.mass_mode,
                    MassMode::OnshapeReported,
                    mass_mode_label(MassMode::OnshapeReported),
                );
            });
        });
        if bundle.overrides.mass_mode != prev_mode {
            edited = true;
        }
        ui.weak(format!(
            "Calculated: {:.2} kg (VEX {:.2} · Al {:.2} · Steel {:.2} · Custom {:.2})",
            mb.calculated_total_kg,
            mb.vex_components_kg,
            mb.aluminum_kg,
            mb.steel_kg,
            mb.custom_parts_kg
        ));
        if let Some(reported) = mb.onshape_reported_kg {
            ui.weak(format!(
                "Onshape reported: {:.2} kg ({} missing material)",
                reported, mb.onshape_mass_missing_count
            ));
        }
        ui.separator();

        let origin = bundle.effective_drivetrain_origin();
        let mut params = bundle.overrides.physics.unwrap_or_else(|| PhysicsParams {
            mass_kg: bundle.constraints.total_mass_kg,
            com_offset_m: origin.point_to_drivetrain(bundle.constraints.com_onshape_m),
            inertia_diag_kg_m2: bundle.constraints.inertia_diag_kg_m2,
            ..PhysicsParams::default()
        });

        let mut changed = false;
        ui.table("physics_params_grid", |ui| {
            changed |= param_row(ui, "Mass", &mut params.mass_kg, 0.5..=30.0, "kg");
            changed |= param_row(
                ui,
                "Omni roller friction",
                &mut params.roller_resistance,
                0.01..=1.5,
                "μ",
            );
            changed |= param_row(
                ui,
                "Omni viscous drag",
                &mut params.roller_viscous_drag,
                0.0..=5.0,
                "N·s/m",
            );
            changed |= param_row(
                ui,
                "Rolling resistance",
                &mut params.rolling_resistance_coeff,
                0.0..=0.40,
                "c_rr",
            );
            changed |= param_row(
                ui,
                "Linear drag",
                &mut params.viscous_lin_drag,
                0.0..=25.0,
                "N·s/m",
            );
            changed |= param_row(
                ui,
                "Drivetrain eff.",
                &mut params.transmission_efficiency,
                0.2..=1.0,
                "η",
            );
            changed |= param_row(
                ui,
                "Bearing stiction",
                &mut params.bearing_stiction_nm,
                0.0..=0.5,
                "N·m",
            );
            changed |= param_row(
                ui,
                "Torque scale",
                &mut params.motor_torque_scale,
                0.2..=2.0,
                "×",
            );
            changed |= param_row(
                ui,
                "IMU gyro noise",
                &mut params.imu_gyro_noise_dps,
                0.0..=5.0,
                "°/s",
            );
            changed |= param_row(
                ui,
                "Distance noise",
                &mut params.distance_noise_m,
                0.0..=0.25,
                "m",
            );
        });

        if changed {
            bundle.overrides.physics = Some(params);
            edited = true;
        }
        if bundle.overrides.physics.is_some() && ui.button("Reset physics defaults") {
            bundle.overrides.physics = None;
            edited = true;
        }
    });
    edited
}

fn mass_mode_label(mode: MassMode) -> &'static str {
    match mode {
        MassMode::VexAndOnshapeHybrid => "Hybrid (VEX + Onshape)",
        MassMode::OnshapeReported => "Onshape MassProperties",
    }
}

fn param_row(
    ui: &mut Form,
    label: &str,
    val: &mut f64,
    range: std::ops::RangeInclusive<f64>,
    suffix: &str,
) -> bool {
    ui.label(label);
    let resp = ui.number(val, Some(range), suffix);
    ui.end_row();
    resp
}
