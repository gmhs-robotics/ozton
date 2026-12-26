//! Contact material overrides and optional sheet properties for a selected CAD occurrence.
use ozton_sim_core::{
    components::polycarbonate::{DENSITY_KG_M3, VEX_MAX_LEGAL_THICKNESS_M},
    spec::CadContactOverride,
    ContactMaterial, Polycarbonate, RobotCadBundle,
};

use crate::{
    workspaces::robot::{PickedCadPart, RobotInteraction, RobotSelection},
    Form,
};

pub(super) fn select_saved(
    ui: &mut Form,
    bundle: &RobotCadBundle,
    interaction: &mut RobotInteraction,
) {
    let sheets = &bundle.overrides.components.polycarbonates;
    let materials = &bundle.overrides.contact_materials;
    if sheets.is_empty() && materials.is_empty() {
        return;
    }
    ui.menu("Modified materials", |ui| {
        for (id, sheet) in sheets {
            let label = if sheet.label.is_empty() {
                id
            } else {
                &sheet.label
            };
            if ui.button(label) {
                interaction.selection = Some(RobotSelection::Polycarbonate(id.clone()));
            }
        }
        for material in materials {
            if ui.button(format!(
                "{} · {}",
                part_name(bundle, &material.occurrence),
                label(material.material)
            )) {
                interaction.selection =
                    Some(RobotSelection::ContactMaterial(material.occurrence.clone()));
            }
        }
    });
}

fn part_name<'a>(bundle: &'a RobotCadBundle, occurrence: &[String]) -> &'a str {
    bundle
        .constraints
        .bodies
        .iter()
        .find(|body| {
            body.colliders
                .iter()
                .any(|collider| collider.occurrence == occurrence)
        })
        .map_or("CAD part", |body| body.id.as_str())
}

fn label(material: ContactMaterial) -> String {
    material.id().replace('_', " ")
}

pub(super) fn show_saved(ui: &mut Form, bundle: &mut RobotCadBundle, id: &str) -> bool {
    let Some(sheet) = bundle.overrides.components.polycarbonates.get(id) else {
        return false;
    };
    let occurrence = sheet.occurrence.clone();
    ui.heading(if sheet.label.is_empty() {
        id
    } else {
        &sheet.label
    });
    ui.card_section("Material", true, |ui| {
        edit_sheet(ui, bundle, id, &occurrence)
    })
    .unwrap_or(false)
}

pub(super) fn show_contact(
    ui: &mut Form,
    bundle: &mut RobotCadBundle,
    occurrence: &[String],
) -> bool {
    ui.card_section("Material", true, |ui| {
        let Some(collider) = bundle
            .constraints
            .bodies
            .iter()
            .flat_map(|body| &body.colliders)
            .find(|collider| !occurrence.is_empty() && collider.occurrence == occurrence)
        else {
            return false;
        };
        let materials = &mut bundle.overrides.contact_materials;
        let mut material = materials
            .iter()
            .find(|entry| entry.occurrence == occurrence)
            .map(|entry| entry.material);
        let current = material;
        ui.label("Contact surface");
        ui.menu(
            current.map_or_else(
                || format!("From CAD · {}", label(collider.contact_material())),
                label,
            ),
            |ui| {
                ui.choice(&mut material, None, "From CAD");
                for option in ContactMaterial::catalog() {
                    ui.choice(&mut material, Some(option), label(option));
                }
            },
        );
        if material == current {
            return false;
        }
        materials.retain(|entry| entry.occurrence != occurrence);
        if let Some(material) = material {
            materials.push(CadContactOverride {
                occurrence: occurrence.to_vec(),
                material,
            });
        }
        true
    })
    .unwrap_or(false)
}

pub(super) fn show_part(ui: &mut Form, bundle: &mut RobotCadBundle, part: &PickedCadPart) -> bool {
    let existing = bundle
        .overrides
        .components
        .polycarbonates
        .iter()
        .find(|(_, sheet)| sheet.occurrence == part.occurrence)
        .map(|(id, _)| id.clone());
    if let Some(id) = existing {
        return ui
            .card_section("Material", true, |ui| {
                edit_sheet(ui, bundle, &id, &part.occurrence)
            })
            .unwrap_or(false);
    }
    let mut edited = show_contact(ui, bundle, &part.occurrence);
    edited |= ui
        .card_section("Sheet properties", false, |ui| {
            if !ui.button("Use polycarbonate sheet properties") {
                return false;
            }
            create_sheet(bundle, part);
            true
        })
        .unwrap_or(false);
    edited
}

fn edit_sheet(ui: &mut Form, bundle: &mut RobotCadBundle, id: &str, occurrence: &[String]) -> bool {
    let sheets = &mut bundle.overrides.components.polycarbonates;
    let sheet = sheets.get_mut(id).expect("selected sheet");
    let mut edited = false;
    ui.label("Contact surface");
    ui.menu(label(sheet.material), |ui| {
        for option in ContactMaterial::catalog() {
            edited |= ui.choice(&mut sheet.material, option, label(option));
        }
    });
    edited |= super::polycarbonate::edit(ui, sheet, ui.p);
    if ui.destructive("Remove sheet properties") {
        sheets.remove(id);
        bundle
            .overrides
            .contact_materials
            .retain(|entry| entry.occurrence != occurrence);
        return true;
    }
    edited
}

fn create_sheet(bundle: &mut RobotCadBundle, part: &PickedCadPart) {
    let hint = bundle
        .effective_drivetrain_origin()
        .point_to_onshape(part.center_drivetrain_m);
    let previous = bundle
        .overrides
        .contact_materials
        .iter()
        .find(|entry| entry.occurrence == part.occurrence)
        .map(|entry| entry.material);
    bundle
        .overrides
        .contact_materials
        .retain(|entry| entry.occurrence != part.occurrence);
    let sheets = &mut bundle.overrides.components.polycarbonates;
    let id = (1..)
        .map(|n| format!("Sheet {n}"))
        .find(|id| !sheets.contains_key(id))
        .expect("unused sheet ID");
    let mut sheet = Polycarbonate {
        label: part.label.trim().to_owned(),
        body_id: part.body_id.clone(),
        occurrence: part.occurrence.clone(),
        thickness_m: if part.min_thickness_m.is_finite() && part.min_thickness_m > 0.0 {
            part.min_thickness_m
        } else {
            VEX_MAX_LEGAL_THICKNESS_M
        },
        area_m2: (part.planar_area_m2 > 1e-6).then_some(part.planar_area_m2),
        baseline_mass_kg: (part.volume_m3 > 1e-9).then_some(part.volume_m3 * DENSITY_KG_M3),
        collider_hint_onshape_m: Some(hint),
        ..Default::default()
    };
    if let Some(material) = previous {
        sheet.material = material;
    }
    sheets.insert(id, sheet);
}
