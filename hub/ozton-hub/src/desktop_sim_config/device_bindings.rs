use std::collections::BTreeMap;

use eframe::egui as eg;
use ozton_robot::{DeviceKind, Robot};
use ozton_sim_core::SimRobotSpec;

pub(super) fn show(ui: &mut eg::Ui, spec: &mut SimRobotSpec, hardware: &Robot) {
    eg::CollapsingHeader::new("CAD device bindings").show(ui, |ui| {
        ui.label("Bind each CAD component to its device in Hardware. Start a new simulation to apply saved wiring and mount changes.");
        eg::Grid::new("cad_device_bindings").show(ui, |ui| {
            for motor in &spec.motors {
                row(ui, &motor.id, &motor.name, DeviceKind::Motor, hardware, &mut spec.device_bindings);
            }
            for sensor in &spec.sensors {
                if let Some(kind) = sensor.project_device_kind() {
                    row(ui, &sensor.id, &sensor.name, kind, hardware, &mut spec.device_bindings);
                }
            }
        });
    });
}

fn row(
    ui: &mut eg::Ui,
    id: &str,
    component: &str,
    kind: DeviceKind,
    hardware: &Robot,
    bindings: &mut BTreeMap<String, String>,
) {
    let mut bound = bindings.get(id).cloned();
    let label = bound.as_ref().map_or_else(
        || "Use CAD settings".into(),
        |key| match hardware.devices.get(key) {
            Some(device) => format!("{} · port {}", device.display_label(key), device.port),
            None => format!("Missing device '{key}'"),
        },
    );
    ui.label(component);
    let original = bound.clone();
    eg::ComboBox::from_id_salt(id)
        .selected_text(label)
        .show_ui(ui, |ui| {
            ui.selectable_value(&mut bound, None, "Use CAD settings");
            for (key, device) in &hardware.devices {
                if device.kind == kind
                    && !bindings
                        .iter()
                        .any(|(owner, used)| owner != id && used == key)
                {
                    ui.selectable_value(
                        &mut bound,
                        Some(key.clone()),
                        format!("{} · port {}", device.display_label(key), device.port),
                    );
                }
            }
        });
    if bound != original {
        if let Some(key) = bound {
            bindings.insert(id.to_owned(), key);
        } else {
            bindings.remove(id);
        }
    }
    ui.end_row();
}
