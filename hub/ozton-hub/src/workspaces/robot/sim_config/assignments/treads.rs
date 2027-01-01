use ozton_onshape_import::vex_catalog::part_label;
use ozton_robot_model::{
    RobotCadBundle, WheelFrictionOverride, WheelSurfaceKind, components::wheel::FlexWheel,
};

use super::Form;

pub(in crate::workspaces::robot::sim_config) fn wheel_friction_ui(
    ui: &mut Form,
    bundle: &mut RobotCadBundle,
    occurrence: Option<&[String]>,
) -> bool {
    let mut edited = false;
    let header = occurrence.map_or_else(
        || format!("Wheel Treads ({})", bundle.constraints.wheels.len()),
        |_| "Wheel tread".into(),
    );
    ui.section(header, occurrence.is_some(), |ui| {
        ui.label("Wheel grip comes from the tread material and the surface it contacts.");
        if bundle.constraints.wheels.iter().any(|wheel| wheel.is_flex_wheel()) {
            ui.label("Flex and compression wheels accept 20–80 Shore A. Reset restores the CAD value. Wheels without a hardness stay rigid.");
        }
        ui.table("wheel_friction_override_grid", |ui| {
            ui.strong("Wheel");
            ui.strong("Type or Shore A");
            ui.strong("");
            ui.end_row();

            for (index, wheel) in bundle.constraints.wheels.iter().enumerate() {
                if occurrence.is_some_and(|path| path != wheel.occurrence) {
                    continue;
                }
                if wheel.is_flex_wheel() {
                    ui.label(format!("{} · {}", index + 1, part_label(&wheel.name)));
                    let key = FlexWheel::key(&wheel.occurrence);
                    let profiles = &mut bundle.overrides.components.flex_wheels;
                    if let Some(mut flex) = profiles.get(&key).copied().or_else(|| wheel.flex_wheel()) {
                        if ui.number(&mut flex.shore_a, Some(FlexWheel::RANGE), "A") {
                            flex.rubber_volume_m3 = None;
                            profiles.insert(key.clone(), flex);
                            edited = true;
                        }
                    } else {
                        ui.menu("Set hardness", |ui| {
                            for shore_a in [30,40,45,60] {
                                if ui.choice(&mut None, Some(shore_a), format!("{shore_a}A")) {
                                    profiles.insert(key.clone(), FlexWheel {shore_a, rubber_volume_m3: None, pads: None});
                                    edited = true;
                                }
                            }
                        });
                    }
                    if ui.enabled_action(profiles.contains_key(&key), "Reset") {
                        profiles.remove(&key);
                        edited = true;
                    }
                    ui.end_row();
                    continue;
                }
                let ov = bundle.overrides.wheel_friction.get(&wheel.body_id).cloned();
                let mut kind = ov
                    .as_ref()
                    .and_then(|o| o.kind)
                    .unwrap_or(wheel.default_kind);
                ui.label(format!(
                    "{} ({:.2}\")",
                    part_label(&wheel.name),
                    wheel.radius_m * 2.0 / 0.0254
                ));
                let prev_kind = kind;
                ui.menu(wheel_kind_label(kind), |ui| {
                    ui.choice(&mut kind, WheelSurfaceKind::Omni, "Omni");
                    ui.choice(&mut kind, WheelSurfaceKind::Traction, "Traction");
                });
                if kind != prev_kind {
                    bundle.overrides.wheel_friction.insert(
                        wheel.body_id.clone(),
                        WheelFrictionOverride { kind: Some(kind) },
                    );
                    edited = true;
                }
                let has_ov = bundle.overrides.wheel_friction.contains_key(&wheel.body_id);
                if ui.enabled_action(has_ov, "Reset") {
                    bundle.overrides.wheel_friction.remove(&wheel.body_id);
                    edited = true;
                }
                ui.end_row();
            }
        });
    });
    edited
}

fn wheel_kind_label(kind: WheelSurfaceKind) -> &'static str {
    match kind {
        WheelSurfaceKind::Omni => "Omni",
        WheelSurfaceKind::Traction => "Traction",
    }
}
