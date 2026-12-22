//! Physics, real VEX/material mass mode & breakdown, and omniwheel roller friction parameters.

use eframe::egui as eg;
use ozton_sim_core::{MassMode, PhysicsParams, RobotCadBundle};

pub(super) fn show(ui: &mut eg::Ui, bundle: &mut RobotCadBundle) -> bool {
    let mut edited = false;
    eg::CollapsingHeader::new("Mass, Physics & Omniwheel Parameters")
        .default_open(false)
        .show(ui, |ui| {
            let mb = &bundle.constraints.mass_breakdown;
            let prev_mode = bundle.overrides.mass_mode;
            ui.horizontal(|ui| {
                ui.label("Mass Source");
                eg::ComboBox::from_id_salt("cad_mass_mode")
                    .selected_text(mass_mode_label(bundle.overrides.mass_mode))
                    .show_ui(ui, |ui| {
                        ui.selectable_value(
                            &mut bundle.overrides.mass_mode,
                            MassMode::VexAndOnshapeHybrid,
                            mass_mode_label(MassMode::VexAndOnshapeHybrid),
                        );
                        ui.selectable_value(
                            &mut bundle.overrides.mass_mode,
                            MassMode::OnshapeReported,
                            mass_mode_label(MassMode::OnshapeReported),
                        );
                    });
            });
            if bundle.overrides.mass_mode != prev_mode {
                edited = true;
            }
            ui.add(
                eg::Label::new(
                    eg::RichText::new(format!(
                        "Calculated: {:.3} kg (VEX {:.3} · Al 6061 {:.3} · Steel {:.3} · Gears/Plastics {:.3} · Custom {:.3})",
                        mb.calculated_total_kg,
                        mb.vex_components_kg,
                        mb.aluminum_kg,
                        mb.steel_kg,
                        mb.plastics_and_gears_kg,
                        mb.custom_parts_kg
                    ))
                    .small()
                    .monospace(),
                )
                .wrap(),
            );
            if let Some(reported) = mb.onshape_reported_kg {
                ui.add(
                    eg::Label::new(
                        eg::RichText::new(format!(
                            "Onshape reported: {:.3} kg ({} parts missing material in Onshape)",
                            reported, mb.onshape_mass_missing_count
                        ))
                        .small()
                        .monospace(),
                    )
                    .wrap(),
                );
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
            eg::Grid::new("physics_params_grid")
                .spacing([12.0, 5.0])
                .show(ui, |ui| {
                    changed |= param_row(ui, "Mass", &mut params.mass_kg, 0.05, 0.5..=30.0, " kg", 3);
                    changed |= param_row(ui, "Longitudinal Grip (mu_long_peak)", &mut params.mu_long_peak, 0.01, 0.1..=2.0, "", 3);
                    changed |= param_row(ui, "Omni Roller Friction (mu_lat_omni)", &mut params.mu_lat_omni, 0.005, 0.01..=1.5, "", 3);
                    changed |= param_row(ui, "Omni Roller Viscous Drag", &mut params.roller_viscous_drag, 0.02, 0.0..=5.0, " N/(m/s)", 3);
                    changed |= param_row(ui, "Traction Lateral Grip", &mut params.mu_lat_traction, 0.01, 0.1..=2.0, "", 3);
                    changed |= param_row(ui, "Rolling Resistance (c_rr)", &mut params.rolling_resistance_coeff, 0.005, 0.0..=0.40, "", 3);
                    changed |= param_row(ui, "Linear Viscous Drag", &mut params.viscous_lin_drag, 0.05, 0.0..=25.0, " N/(m/s)", 3);
                    changed |= param_row(ui, "Transmission Efficiency", &mut params.transmission_efficiency, 0.01, 0.2..=1.0, "", 3);
                    changed |= param_row(ui, "Bearing Stiction", &mut params.bearing_stiction_nm, 0.005, 0.0..=0.5, " N·m", 3);
                    changed |= param_row(ui, "Motor Torque Scale", &mut params.motor_torque_scale, 0.01, 0.2..=2.0, "x", 3);
                    changed |= param_row(ui, "IMU Gyro Noise", &mut params.imu_gyro_noise_dps, 0.01, 0.0..=5.0, " °/s", 3);
                    changed |= param_row(ui, "Distance Sensor Noise", &mut params.distance_noise_m, 0.001, 0.0..=0.25, " m", 4);
                });

            if changed {
                bundle.overrides.physics = Some(params);
                edited = true;
            }
            if bundle.overrides.physics.is_some()
                && ui.small_button("Reset Physics to CAD Defaults").clicked()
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
    ui: &mut eg::Ui,
    label: &str,
    val: &mut f64,
    speed: f64,
    range: std::ops::RangeInclusive<f64>,
    suffix: &str,
    decimals: usize,
) -> bool {
    ui.label(label);
    let resp = ui.add(
        eg::DragValue::new(val)
            .speed(speed)
            .range(range)
            .suffix(suffix)
            .fixed_decimals(decimals),
    );
    ui.end_row();
    resp.changed()
}
