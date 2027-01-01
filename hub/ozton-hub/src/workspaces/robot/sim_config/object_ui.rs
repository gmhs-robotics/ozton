//! Contextual properties for the selected robot object.
mod collisions {
    //! Per-occurrence contact settings for single and mixed selections.
    use ozton_robot_model::RobotCadBundle;

    use super::{Form, RobotSelection};

    pub(super) fn show(
        ui: &mut Form,
        bundle: &mut RobotCadBundle,
        items: &[RobotSelection],
        skipped: &std::collections::BTreeSet<Vec<String>>,
    ) -> bool {
        let cad = &bundle.constraints;
        let paths: Vec<_> = items
            .iter()
            .filter_map(|item| match item {
                RobotSelection::CadPart(part) => Some(&part.occurrence),
                RobotSelection::ContactMaterial(path) => Some(path),
                RobotSelection::Polycarbonate(id) => bundle
                    .overrides
                    .components
                    .polycarbonates
                    .get(id)
                    .map(|sheet| &sheet.occurrence),
                RobotSelection::CadComponent(id) => cad
                    .motors
                    .iter()
                    .find(|motor| motor.id == *id)
                    .map(|m| &m.occurrence)
                    .or_else(|| {
                        cad.sensors
                            .iter()
                            .find(|sensor| sensor.id == *id)
                            .map(|s| &s.occurrence)
                    }),
                _ => None,
            })
            .filter(|path| !path.is_empty())
            .collect();
        if paths.is_empty() {
            return false;
        }
        let disabled = &mut bundle.overrides.disabled_collisions;
        let forced = &mut bundle.overrides.enabled_collisions;
        let automatic = paths.iter().filter(|path| skipped.contains(**path)).count();
        let off = automatic + paths.iter().filter(|p| disabled.contains(**p)).count();
        if automatic > 0 {
            ui.weak(if paths.len() == 1 {
                "Off automatically · shielded fastener".to_owned()
            } else {
                format!("{automatic} shielded fasteners skipped automatically")
            });
        }
        let manual = paths
            .iter()
            .any(|p| forced.contains(*p) || disabled.contains(*p));
        let choice = if off > 0 && off < paths.len() {
            ui.label(format!("Collisions off for {off} of {} parts", paths.len()));
            if ui.button("Enable all") {
                Some(true)
            } else if ui.button("Disable all") {
                Some(false)
            } else {
                None
            }
        } else {
            let mut enabled = off == 0;
            ui.toggle(&mut enabled, "Collisions").then_some(enabled)
        };
        if choice.is_none() && !(manual && ui.button("Use automatic collisions")) {
            return false;
        }
        for path in paths {
            forced.remove(path);
            disabled.remove(path);
            match choice {
                Some(true) => {
                    forced.insert(path.clone());
                }
                Some(false) => {
                    disabled.insert(path.clone());
                }
                None => {}
            }
        }
        true
    }
}

use super::{assignments, cad_device_for_occurrence, device_bindings, materials, SimConfigPanel};
use crate::{
    workspaces::robot::{object, RobotInteraction, RobotSection, RobotSelection},
    Form,
};

impl SimConfigPanel {
    pub(crate) fn object_ui(&mut self, ui: &mut Form, interaction: &mut RobotInteraction) {
        let (Some(bundle), Some(selection)) = (&mut self.bundle, interaction.selection.clone())
        else {
            return;
        };
        let properties = interaction.section == RobotSection::Part;
        if let Some((ok, message)) = &interaction.notice {
            ui.colored_label(if *ok { ui.p.green } else { ui.p.yellow }, message);
        }
        let contacts_changed = properties
            && collisions::show(
                ui,
                bundle,
                interaction.selected(),
                self.compiler.skipped_fasteners(),
            );
        let edited = match selection {
            RobotSelection::Multiple(items) => {
                ui.heading(format!("{} selected", items.len()));
                for item in items {
                    match item {
                        RobotSelection::CadPart(part) => ui.label(part.label),
                        RobotSelection::RubberBand(id) => ui.label(id),
                        _ => {}
                    }
                }
                false
            }
            RobotSelection::Roller(_) => {
                let added = self.roller.show_roller(ui, bundle);
                if added || ui.button("Cancel roller") {
                    interaction.clear_selection();
                }
                added
            }
            RobotSelection::CadPart(part) => {
                ui.heading(&part.label);
                let kind = part.kind(Some(bundle));
                if !properties && kind == "Unidentified" {
                    ui.weak("CAD part · No catalog match");
                }
                let mut finish_changed = false;
                if properties {
                    let finishes = &mut bundle.overrides.components.finishes;
                    let active = finishes
                        .iter()
                        .find(|(path, _)| *path == part.occurrence)
                        .map(|(_, finish)| finish.as_str())
                        .unwrap_or("CAD");
                    ui.menu(format!("Finish · {active}"), |ui| {
                        for (name, key) in [
                            ("Use CAD appearance", ""),
                            ("Black hub", "hub"),
                            ("Steel", "steel"),
                            ("Aluminum", "aluminum"),
                        ] {
                            if ui.button(name) {
                                finishes.retain(|(path, _)| *path != part.occurrence);
                                if !key.is_empty() {
                                    finishes.push((part.occurrence.clone(), key.into()));
                                }
                                finish_changed = true;
                            }
                        }
                    });
                }
                let edited = if kind == "Clear sheet" {
                    ui.label(format!(
                        "Clear sheet · {:.3}\" thick",
                        part.min_thickness_m / ozton_robot_model::spec::INCH_M
                    ));
                    if ui.button("Use polycarbonate") {
                        materials::create_sheet(bundle, &part);
                        true
                    } else {
                        properties && materials::show_contact(ui, bundle, &part.occurrence)
                    }
                } else if !properties {
                    if kind == "Unidentified" {
                        let mut edited = false;
                        ui.menu("Set object type", |ui| {
                            if ui.button("Polycarbonate") {
                                materials::create_sheet(bundle, &part);
                                edited = true;
                            }
                            if ui.button("Custom CAD part") {
                                edited = bundle
                                    .overrides
                                    .custom_parts
                                    .insert(part.occurrence.clone());
                            }
                        });
                        edited
                    } else {
                        ui.label(format!("Type · {kind}"));
                        kind == "Custom CAD part"
                            && ui.destructive("Clear object type")
                            && bundle.overrides.custom_parts.remove(&part.occurrence)
                    }
                } else if let Some(id) = cad_device_for_occurrence(bundle, &part.occurrence) {
                    device_bindings::show_port(ui, bundle, &id)
                        | assignments::shaft_ui(ui, bundle, &id)
                } else if let Some(wheel) =
                    object::wheel_at(bundle, &part.occurrence).filter(|_| kind == "Wheel")
                {
                    let occurrence = wheel.occurrence.clone();
                    assignments::treads::wheel_friction_ui(ui, bundle, Some(&occurrence))
                } else if kind == "Polycarbonate" {
                    let id = bundle
                        .overrides
                        .components
                        .polycarbonates
                        .iter()
                        .find(|(_, sheet)| sheet.occurrence == part.occurrence)
                        .map(|(id, _)| id.clone());
                    id.is_some_and(|id| {
                        let mut edited = materials::show_saved(ui, bundle, &id);
                        if let Some(sheet) = bundle.overrides.components.polycarbonates.get_mut(&id)
                        {
                            edited |= materials::remeasure(ui, sheet, &part);
                        }
                        edited
                    })
                } else {
                    materials::show_contact(ui, bundle, &part.occurrence)
                };
                let was_custom = bundle.overrides.custom_parts.contains(&part.occurrence);
                let assigned = !edited && self.product_picker.show(ui, bundle, &part);
                if assigned {
                    self.dirty = true;
                    self.parts.invalidate();
                }
                // Product identities only affect inventory. Removing a custom
                // designation can also make a fastener eligible for filtering.
                edited
                    || finish_changed
                    || (assigned && was_custom && bundle.overrides.skip_shielded_fasteners)
            }
            RobotSelection::CadComponent(id) => {
                let kind = bundle.constraints.component_kind(&id);
                if properties {
                    device_bindings::show_port(ui, bundle, &id)
                        | assignments::shaft_ui(ui, bundle, &id)
                } else {
                    ui.heading(id);
                    ui.label(if kind == Some(ozton_robot::DeviceKind::Motor) {
                        "Type · Motor"
                    } else {
                        "Type · Sensor"
                    });
                    false
                }
            }
            RobotSelection::RubberBand(id) => {
                if properties {
                    self.band_editor.show(ui, bundle, interaction)
                } else {
                    ui.heading(id);
                    ui.label("Type · Rubber band");
                    false
                }
            }
            RobotSelection::Polycarbonate(id) => {
                if properties {
                    let edited = materials::show_saved(ui, bundle, &id);
                    if !bundle.overrides.components.polycarbonates.contains_key(&id) {
                        interaction.clear_selection();
                    }
                    edited
                } else {
                    ui.heading(id);
                    ui.label("Type · Polycarbonate");
                    false
                }
            }
            RobotSelection::ContactMaterial(path) if properties => {
                materials::show_contact(ui, bundle, &path)
            }
            _ => false,
        };
        if edited || contacts_changed {
            self.dirty = true;
            self.revision += 1;
            let snapshot = bundle.clone();
            if edited {
                self.recompile(&snapshot);
            } else {
                self.compile_preview(&snapshot);
            }
        }
    }
}
