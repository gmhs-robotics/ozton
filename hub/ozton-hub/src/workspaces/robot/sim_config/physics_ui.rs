//! Physics, real VEX/material mass mode & breakdown, and omniwheel roller friction parameters.

use ozton_robot_model::{MassMode, PhysicsParams, RobotCadBundle};

use crate::Form;

pub(super) fn show(
    ui: &mut Form,
    bundle: &mut RobotCadBundle,
    compiled: Option<PhysicsParams>,
    selected: &mut String,
) -> bool {
    let mut edited = false;
    ui.card_section("Assembly mass", true, |ui| {
        if let Some(p) = compiled {
            ui.readout("Simulation mass", format!("{:.3} kg", p.mass_kg));
        }
        if bundle.overrides.physics.is_some() && !bundle.overrides.derive_mass {
            ui.weak("Saved mass, center of mass and inertia override the assembly totals.");
            if ui.button("Use assembly mass and inertia") {
                bundle.overrides.derive_mass = true;
                edited = true;
            }
        }
        let available = bundle.onshape_mass_scale().is_some();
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
                if available {
                    ui.choice(
                        &mut bundle.overrides.mass_mode,
                        MassMode::OnshapeReported,
                        mass_mode_label(MassMode::OnshapeReported),
                    );
                }
            });
        });
        if !available {
            ui.weak(if prev_mode == MassMode::OnshapeReported {
                "Onshape total unavailable. Using hybrid body masses."
            } else {
                "Onshape total unavailable."
            });
        }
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
    });
    ui.card_section("Device timing", false, |ui| {
        edited |= device_timing(ui, bundle, selected);
    });
    ui.card_section("Live tuning", true, |ui| {
        let mut params = bundle.overrides.physics.unwrap_or_default();
        let mut changed = false;
        ui.table("physics_params_grid", |ui| {
            changed |= param_row(
                ui,
                "Tire grip on foam",
                &mut params.tire_grip_scale,
                0.0..=f64::MAX,
                "×",
            );
            changed |= param_row(
                ui,
                "Omni lateral drag",
                &mut params.omni_lateral_scale,
                0.0..=f64::MAX,
                "×",
            );
            changed |= param_row(
                ui,
                "Rolling resistance",
                &mut params.rolling_resistance_coeff,
                0.0..=f64::MAX,
                "c_rr",
            );
            changed |= param_row(
                ui,
                "IMU scale error",
                &mut params.imu_scale_error,
                (-1.0_f64).next_up()..=f64::MAX,
                "fraction",
            );
            changed |= param_row(
                ui,
                "Torque scale",
                &mut params.motor_torque_scale,
                0.0_f64.next_up()..=f64::MAX,
                "×",
            );
            changed |= param_row(
                ui,
                "IMU gyro noise",
                &mut params.imu_gyro_noise_dps,
                0.0..=f64::MAX,
                "°/s",
            );
            changed |= param_row(
                ui,
                "Distance noise",
                &mut params.distance_noise_m,
                0.0..=f64::MAX,
                "m",
            );
        });

        if changed {
            if bundle.overrides.physics.is_none() {
                bundle.overrides.derive_mass = true;
            }
            bundle.overrides.physics = Some(params);
            edited = true;
        }
        if bundle.overrides.physics.is_some() && ui.button("Reset tuning and mass overrides") {
            bundle.overrides.physics = None;
            bundle.overrides.derive_mass = false;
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

fn device_timing(ui: &mut Form, bundle: &mut RobotCadBundle, selected: &mut String) -> bool {
    use ozton_robot::DeviceKind;
    let mut devices: Vec<_> = bundle
        .hardware
        .components
        .iter()
        .filter(|(_, part)| part.kind != DeviceKind::Radio)
        .filter_map(|(id, part)| Some((part.smart_port?, id, part)))
        .collect();
    devices.sort_by_key(|(port, ..)| *port);
    let Some((_, first, _)) = devices.first() else {
        ui.weak("Wire a motor or sensor to configure timing.");
        return false;
    };
    if !devices.iter().any(|(_, id, _)| *id == selected) {
        selected.clone_from(first);
    }
    ui.select(
        "Device",
        selected,
        devices.into_iter().map(|(port, id, part)| {
            (
                id.clone(),
                format!(
                    "{port} · {:?} {}",
                    part.kind,
                    part.label.as_deref().unwrap_or_default()
                ),
            )
        }),
    );
    ui.weak("Jitter adds a random delay up to this limit. Save the project and restart the simulation to apply changes.");
    let profiles = &mut bundle.overrides.components;
    let mut link = profiles
        .smart_ports
        .get(selected)
        .copied()
        .unwrap_or_default();
    let mut edited = false;
    ui.scope(selected.as_str(), |ui| {
        ui.table("timing", |ui| {
            for (label, value) in [
                ("Latency", &mut link.latency_ms),
                ("Jitter", &mut link.jitter_ms),
            ] {
                ui.label(label);
                ui.scope(label, |ui| {
                    edited |= ui.number(value, None, "ms");
                });
                ui.end_row();
            }
            let mut loss = link.loss_probability * 100.;
            if param_row(ui, "Report loss", &mut loss, 0.0..=100.0, "%") {
                link.loss_probability = loss / 100.;
                edited = true;
            }
        });
    });
    if edited {
        if link == Default::default() {
            profiles.smart_ports.remove(selected);
        } else {
            profiles.smart_ports.insert(selected.clone(), link);
        }
    }
    if bundle
        .hardware
        .components
        .get(selected)
        .is_some_and(|p| p.kind == DeviceKind::Motor)
    {
        let mut motor = profiles.motors.get(selected).copied().unwrap_or_default();
        let mut response = motor.velocity_response_s.unwrap_or_default() * 1000.;
        let mut cable = motor.smart_cable_m.unwrap_or_default();
        ui.scope(("velocity", selected.as_str()), |ui| {
            ui.label("Velocity response (0 uses catalog)");
            let response_changed = ui.number(&mut response, Some(0.0..=f64::MAX), "ms");
            ui.label("Smart Cable length (0 disables estimate)");
            let cable_changed = ui.number(&mut cable, Some(0.0..=f64::MAX), "m");
            if response_changed || cable_changed {
                motor.velocity_response_s = (response > 0.).then_some(response / 1000.);
                if cable_changed {
                    motor.smart_cable_m = (cable > 0.).then_some(cable);
                    motor.series_resistance_ohm = 0.;
                }
                if motor == Default::default() {
                    profiles.motors.remove(selected);
                } else {
                    profiles.motors.insert(selected.clone(), motor);
                }
                edited = true;
            }
        });
    }
    edited
}
