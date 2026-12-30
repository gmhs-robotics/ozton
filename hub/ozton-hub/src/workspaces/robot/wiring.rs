//! Wiring uses stable IDs for editing and the firmware resolver for the preview.
mod preview;
use ozton_robot::{
    calibration::Calibration,
    ozcad::FirmwareHardware,
    wiring::{Field, Wiring},
    Robot,
};
use ozton_robot_model::RobotCadBundle;

use crate::Form;

pub(super) struct Preview {
    revision: u64,
    profile: Option<Calibration>,
    firmware: Result<FirmwareHardware, String>,
}

pub(super) fn cad_ui(
    ui: &mut Form,
    bundle: &mut RobotCadBundle,
    cache: &mut Option<Preview>,
    revision: u64,
    profile: Option<&Calibration>,
    legacy: bool,
) -> bool {
    let mut changed = false;
    ui.card_section("Rust hardware", true, |ui| {
        let devices = bundle.description().devices;
        changed = edit(ui, &mut bundle.hardware.wiring, &devices, true, legacy);
        if changed
            || cache
                .as_ref()
                .is_none_or(|p| p.revision != revision || p.profile.as_ref() != profile)
        {
            *cache = Some(Preview {
                revision: revision + u64::from(changed),
                profile: profile.cloned(),
                firmware: bundle
                    .firmware_hardware(profile.cloned().unwrap_or_default())
                    .map_err(|e| e.to_string()),
            });
        }
        if let Some(p) = cache {
            match &p.firmware {
                Ok(fw) => preview::show(ui, fw.hardware(), true, legacy),
                Err(error) => ui.colored_label(ui.p.red, error),
            }
        }
    });
    changed
}

pub(super) fn yaml_ui(ui: &mut Form, robot: &mut Robot, legacy: bool) -> bool {
    let mut changed = false;
    ui.card_section("Rust hardware", true, |ui| {
        changed = edit(ui, &mut robot.wiring, &robot.devices, false, legacy);
        preview::show(ui, robot.hardware(None), false, legacy);
    });
    changed
}

fn edit(
    ui: &mut Form,
    settings: &mut Option<Wiring>,
    devices: &std::collections::BTreeMap<String, ozton_robot::Device>,
    cad: bool,
    legacy: bool,
) -> bool {
    let mut changed = false;
    if settings.is_none() && ui.button("Use named groups") {
        let wiring = settings.get_or_insert_default();
        for (id, device) in devices {
            let mut suggestion = device.clone();
            if !cad {
                suggestion.label = Some(id.clone());
            }
            wiring.suggest(id, &suggestion);
        }
        changed = true;
    }
    let Some(wiring) = settings else { return false };
    if legacy && ui.button("Cancel migration") {
        *settings = None;
        return true;
    }
    if ui.button("Add group") {
        let mut n = 1;
        while wiring.groups.contains_key(&format!("group_{n}")) {
            n += 1;
        }
        let name = format!("group_{n}");
        wiring
            .groups
            .insert(name.clone(), Field { name, group: None });
        changed = true;
    }
    let options = parents(wiring);
    let mut remove = None;
    for (id, group) in &mut wiring.groups {
        ui.scope(id, |ui| {
            ui.label("Group name");
            changed |= edit_field(
                ui,
                group,
                options
                    .iter()
                    .filter(|(key, _)| key.as_ref() != Some(id))
                    .cloned(),
            );
            if ui.destructive("Remove group") {
                remove = Some(id.clone());
            }
        });
    }
    if let Some((id, removed)) =
        remove.and_then(|id| wiring.groups.remove(&id).map(|group| (id, group)))
    {
        for field in wiring
            .groups
            .values_mut()
            .chain(wiring.devices.values_mut())
        {
            if field.group.as_ref() == Some(&id) {
                field.group.clone_from(&removed.group);
            }
        }
        changed = true;
    }
    ui.collapsing("Device names and groups", |ui| {
        if cad {
            ui.weak("Leave drive motors and selected tracking sensors at the root.");
        }
        let mut items: Vec<_> = devices.iter().collect();
        items.sort_by_key(|(_, device)| device.port);
        for (id, device) in items {
            if wiring.devices.contains_key(id) {
                ui.scope(id, |ui| {
                    ui.label(format!("P{} · {}", device.port, device.display_label(id)));
                    changed |= edit_device(ui, wiring, id);
                });
            }
        }
    });
    changed
}

fn parents(wiring: &Wiring) -> Vec<(Option<String>, String)> {
    std::iter::once((None, "Root".into()))
        .chain(wiring.groups.keys().map(|id| {
            (
                Some(id.clone()),
                wiring.group_path(id).unwrap_or_else(|_| id.clone()),
            )
        }))
        .collect()
}

pub(super) fn edit_device(ui: &mut Form, wiring: &mut Wiring, id: &str) -> bool {
    let options = parents(wiring);
    wiring
        .devices
        .get_mut(id)
        .is_some_and(|field| edit_field(ui, field, options))
}

fn edit_field(
    ui: &mut Form,
    field: &mut Field,
    options: impl IntoIterator<Item = (Option<String>, String)>,
) -> bool {
    let changed = ui.text(&mut field.name, "Rust identifier");
    let previous = field.group.clone();
    ui.select("Parent", &mut field.group, options);
    changed || field.group != previous
}
