//! Physics, real VEX/material mass mode & breakdown, and omniwheel roller friction parameters.

use ozton_robot_model::{
    components::wheel, engineering, MassMode, RobotCadBundle, SimRobotSpec, WheelSurfaceKind,
};

use crate::Form;

pub(super) fn show(
    ui: &mut Form,
    bundle: &mut RobotCadBundle,
    compiled: Option<&SimRobotSpec>,
    selected: &mut String,
    selected_wheel: &mut String,
) -> bool {
    let mut edited = false;
    ui.card_section("Assembly mass", true, |ui| {
        if let Some(p) = compiled {
            ui.readout("Simulation mass", format!("{:.3} kg", p.physics.mass_kg));
        }
        if bundle.overrides.mass_override.is_some() {
            ui.weak("Saved mass, center of mass and inertia override the assembly totals.");
            if ui.button("Use assembly mass and inertia") {
                bundle.overrides.mass_override = None;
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
    ui.card_section("Device properties", false, |ui| {
        edited |= device_timing(ui, bundle, selected);
    });
    if let Some(spec) = compiled {
        ui.card_section("Wheel contacts", false, |ui| {
            let wheels: Vec<_> = spec
                .bodies
                .iter()
                .flat_map(|body| {
                    body.wheel_contacts()
                        .map(|(id, _, kind, _)| (id, &body.name, kind))
                })
                .collect();
            let Some((first, ..)) = wheels.first() else {
                ui.weak("No wheel surfaces in the assembly.");
                return;
            };
            if !wheels.iter().any(|(id, ..)| id == selected_wheel) {
                selected_wheel.clone_from(first);
            }
            ui.select(
                "Wheel",
                selected_wheel,
                wheels
                    .iter()
                    .enumerate()
                    .map(|(index, (id, name, _))| (id.clone(), format!("{} · {name}", index + 1))),
            );
            let omni = wheels
                .iter()
                .any(|(id, _, kind)| id == selected_wheel && *kind == WheelSurfaceKind::Omni);
            edited |= edit(
                ui,
                "tread",
                selected_wheel,
                &mut bundle.overrides.components.wheels,
                |ui, wheel| {
                    use wheel::{
                        omni::{DEFAULT_RESISTANCE, DEFAULT_VISCOUS_DRAG},
                        DEFAULT_ROLLING_RESISTANCE,
                    };
                    property(ui, "Foam grip", &mut wheel.foam_grip_scale, 1., "×");
                    property(
                        ui,
                        "Rolling resistance",
                        &mut wheel.rolling_resistance_coeff,
                        DEFAULT_ROLLING_RESISTANCE,
                        "",
                    );
                    if omni {
                        property(
                            ui,
                            "Roller resistance",
                            &mut wheel.roller_resistance_coeff,
                            DEFAULT_RESISTANCE,
                            "",
                        );
                        property(
                            ui,
                            "Bearing drag",
                            &mut wheel.roller_viscous_drag,
                            DEFAULT_VISCOUS_DRAG,
                            "N·s/m",
                        );
                    }
                },
            );
        });
    }
    edited
}

fn edit<T: Copy + Default + PartialEq>(
    ui: &mut Form,
    group: &str,
    id: &str,
    profiles: &mut std::collections::BTreeMap<String, T>,
    draw: impl FnOnce(&mut Form, &mut T),
) -> bool {
    let original = profiles.get(id).copied().unwrap_or_default();
    let mut profile = original;
    ui.scope(id, |ui| ui.table(group, |ui| draw(ui, &mut profile)));
    if profile == original {
        return false;
    }
    if profile == T::default() {
        profiles.remove(id);
    } else {
        profiles.insert(id.to_owned(), profile);
    }
    true
}

fn property(ui: &mut Form, label: &str, value: &mut Option<f64>, default: f64, unit: &str) {
    let mut current = value.unwrap_or(default);
    if param_row(ui, label, &mut current, 0.0..=f64::MAX, unit) {
        *value = (current != default).then_some(current);
    }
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
    let mut edited = edit(
        ui,
        "link",
        selected,
        &mut profiles.smart_ports,
        |ui, link| {
            for (label, value) in [
                ("Latency", &mut link.latency_ms),
                ("Jitter", &mut link.jitter_ms),
            ] {
                ui.label(label);
                ui.scope(label, |ui| {
                    ui.number(value, None, "ms");
                });
                ui.end_row();
            }
            let mut loss = link.loss_probability * 100.;
            if param_row(ui, "Report loss", &mut loss, 0.0..=100.0, "%") {
                link.loss_probability = loss / 100.;
            }
        },
    );
    edited |= match bundle
        .hardware
        .components
        .get(selected)
        .map(|part| part.kind)
    {
        Some(DeviceKind::Motor) => {
            edit(ui, "device", selected, &mut profiles.motors, |ui, motor| {
                for (label, scale) in [
                    ("Torque scale", &mut motor.torque_scale),
                    ("Speed scale", &mut motor.speed_scale),
                ] {
                    param_row(ui, label, scale, 0.0_f64.next_up()..=f64::MAX, "×");
                }
                let mut response = motor.velocity_response_s.unwrap_or_default() * 1000.;
                if param_row(
                    ui,
                    "Velocity response (0 uses catalog)",
                    &mut response,
                    0.0..=f64::MAX,
                    "ms",
                ) {
                    motor.velocity_response_s = (response > 0.).then_some(response / 1000.);
                }
                let mut cable = motor.smart_cable_m.unwrap_or_default();
                if param_row(
                    ui,
                    "Smart Cable length (0 disables estimate)",
                    &mut cable,
                    0.0..=f64::MAX,
                    "m",
                ) {
                    motor.smart_cable_m = (cable > 0.).then_some(cable);
                    motor.series_resistance_ohm = 0.;
                }
            })
        }
        Some(DeviceKind::Inertial) => {
            edit(ui, "device", selected, &mut profiles.imus, |ui, imu| {
                let mut error = imu.scale_error.unwrap_or_default();
                if param_row(
                    ui,
                    "Scale error",
                    &mut error,
                    (-1.0_f64).next_up()..=f64::MAX,
                    "fraction",
                ) {
                    imu.scale_error = (error != 0.).then_some(error);
                }
                property(
                    ui,
                    "Gyro noise",
                    &mut imu.noise_dps,
                    engineering::imu_device::GYRO_NOISE_DPS,
                    "°/s",
                );
            })
        }
        Some(DeviceKind::Distance) => edit(
            ui,
            "device",
            selected,
            &mut profiles.distances,
            |ui, distance| {
                property(
                    ui,
                    "Noise at 1 m",
                    &mut distance.noise_m,
                    engineering::distance_device::NOISE_M,
                    "m",
                );
            },
        ),
        _ => false,
    };
    edited
}
