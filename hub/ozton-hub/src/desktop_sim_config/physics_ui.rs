//! Physics, real VEX/material mass mode & breakdown, and omniwheel roller friction parameters.

use ozton_sim_core::{MassMode, PhysicsParams, RobotCadBundle};

use crate::Form;

pub(super) fn show(ui: &mut Form, bundle: &mut RobotCadBundle) -> bool {
    let mut edited = false;
    ui.section("Mass, Physics & Omniwheel Parameters",false,|ui| {
            let mb = &bundle.constraints.mass_breakdown;
            let prev_mode = bundle.overrides.mass_mode;
            ui.row(|ui| {
                ui.label("Mass Source");
                ui.menu(mass_mode_label(bundle.overrides.mass_mode),|ui| {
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
            ui.label(format!(
                        "Calculated: {:.3} kg (VEX {:.3} · Al 6061 {:.3} · Steel {:.3} · Gears/Plastics {:.3} · Custom {:.3})",
                        mb.calculated_total_kg,
                        mb.vex_components_kg,
                        mb.aluminum_kg,
                        mb.steel_kg,
                        mb.plastics_and_gears_kg,
                        mb.custom_parts_kg
                    ));
            if let Some(reported) = mb.onshape_reported_kg {
                ui.label(format!(
                            "Onshape reported: {:.3} kg ({} parts missing material in Onshape)",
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
            ui.table("physics_params_grid",|ui| {
                    changed |= param_row(ui, "Mass", &mut params.mass_kg, 0.5..=30.0, " kg");
                    changed |= param_row(ui, "Longitudinal Grip (mu_long_peak)", &mut params.mu_long_peak, 0.1..=2.0, "");
                    changed |= param_row(ui, "Omni Roller Friction (mu_lat_omni)", &mut params.mu_lat_omni, 0.01..=1.5, "");
                    changed |= param_row(ui, "Omni Roller Viscous Drag", &mut params.roller_viscous_drag, 0.0..=5.0, " N/(m/s)");
                    changed |= param_row(ui, "Traction Lateral Grip", &mut params.mu_lat_traction, 0.1..=2.0, "");
                    changed |= param_row(ui, "Rolling Resistance (c_rr)", &mut params.rolling_resistance_coeff, 0.0..=0.40, "");
                    changed |= param_row(ui, "Linear Viscous Drag", &mut params.viscous_lin_drag, 0.0..=25.0, " N/(m/s)");
                    changed |= param_row(ui, "Transmission Efficiency", &mut params.transmission_efficiency, 0.2..=1.0, "");
                    changed |= param_row(ui, "Bearing Stiction", &mut params.bearing_stiction_nm, 0.0..=0.5, " N·m");
                    changed |= param_row(ui, "Motor Torque Scale", &mut params.motor_torque_scale, 0.2..=2.0, "x");
                    changed |= param_row(ui, "IMU Gyro Noise", &mut params.imu_gyro_noise_dps, 0.0..=5.0, " °/s");
                    changed |= param_row(ui, "Distance Sensor Noise", &mut params.distance_noise_m, 0.0..=0.25, " m");
                });

            if changed {
                bundle.overrides.physics = Some(params);
                edited = true;
            }
            if bundle.overrides.physics.is_some()
                && ui.button("Reset Physics to CAD Defaults")
            {
                bundle.overrides.physics = None;
                edited = true;
            }
        });
    edited
}

fn mass_mode_label(mode: MassMode) -> &'static str {
    match mode {
        MassMode::VexAndOnshapeHybrid => "VEX Specs + Material & Custom Onshape (Hybrid)",
        MassMode::OnshapeReported => "Onshape Assembly MassProperties",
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
