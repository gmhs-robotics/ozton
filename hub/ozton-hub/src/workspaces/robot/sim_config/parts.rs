//! Robot parts and mass accounting, shared with the viewport's object inspector.
mod cost;
mod cost_ui;
mod extras {
    //! Components specified outside the CAD assembly. Keep their quantities
    //! separate so the CAD mass and the occurrence count describe the same model.
    use std::collections::BTreeMap;

    use ozton_onshape_import::vex_catalog::products::{by_key, by_sku, Product};
    use ozton_robot::{DeviceKind, MotorKind};
    use ozton_robot_model::{Attachment, RobotCadBundle};

    use super::product_picker::store_button;
    use crate::Form;

    #[derive(Default)]
    pub(super) struct Extras {
        pub(super) items: BTreeMap<&'static str, (usize, Option<&'static Product>)>,
    }

    fn cartridge(gearset: MotorKind) -> Option<&'static str> {
        match gearset {
            MotorKind::Blue => Some("cartridge/blue"),
            MotorKind::Red => Some("cartridge/red"),
            MotorKind::Exp | MotorKind::Green => None,
        }
    }

    impl Extras {
        pub(super) fn build(bundle: &RobotCadBundle) -> Self {
            let mut extras = Self::default();
            let ov = &bundle.overrides;
            let mut device = |key| {
                if let Some(p) = by_key(key) {
                    extras.items.entry(&p.name).or_insert((0, Some(p))).0 += 1;
                }
            };
            if ov.include_battery && bundle.constraints.detected_battery.is_none() {
                device("device/battery");
            }
            if ov.include_brain && bundle.constraints.detected_brain.is_none() {
                device("device/brain");
            }
            for part in bundle
                .hardware
                .components
                .values()
                .filter(|p| p.attachment != Attachment::Cad)
            {
                if part.kind == DeviceKind::Motor {
                    if let Some(key) = part.gearset.and_then(cartridge) {
                        device(key);
                    }
                }
                device(match part.kind {
                    DeviceKind::Motor if part.gearset == Some(MotorKind::Exp) => "motor/exp",
                    DeviceKind::Motor => "motor/v5",
                    DeviceKind::Radio => "device/radio",
                    DeviceKind::Rotation => "device/rotation",
                    DeviceKind::Distance => "device/distance",
                    DeviceKind::Inertial => "device/imu",
                });
            }
            // V5 11W motors ship with green cartridges. Include replacement ratios
            // for both CAD and separately configured motors, even before port wiring.
            for motor in &bundle.constraints.motors {
                let gearset = bundle
                    .hardware
                    .components
                    .get(&motor.id)
                    .and_then(|d| d.gearset)
                    .unwrap_or_else(|| motor.default_gearset.robot_kind());
                if let Some(key) = cartridge(gearset) {
                    device(key);
                }
            }
            let components = &ov.components;
            let bands = components.rubber_bands.values().map(|band| {
                band.spec
                    .map_or((None, 1), |spec| (Some(spec.model), spec.effective_count()))
            });
            for (model, count) in bands {
                let label = model.map_or("Custom rubber band", |m| m.label());
                let product = model.and_then(|m| m.entry().sku).and_then(by_sku);
                extras.items.entry(label).or_insert((0, product)).0 += usize::from(count);
            }
            extras
        }

        pub(super) fn show(&self, ui: &mut Form) {
            let count: usize = self.items.values().map(|(n, _)| n).sum();
            if count == 0 {
                return;
            }
            ui.section(format!("Outside CAD · {count}"), false, |ui| {
                for (&name, &(qty, product)) in &self.items {
                    ui.scope(name, |ui| {
                        ui.label(format!("{qty} × {name}"));
                        if let Some(p) = product {
                            ui.row(|ui| {
                                store_button(ui, p);
                                ui.weak(p.skus.join(" · "));
                            });
                        }
                    });
                }
            });
        }
    }
}
mod inventory {
    //! Count CAD occurrences, folding a purchased wheel's hub and rollers together.
    //! Individual accessories retain their own paths even under a wheel assembly.
    use std::collections::{BTreeMap, HashSet};

    use ozton_onshape_import::vex_catalog::{part_label, products::Product};
    use ozton_robot_model::RobotCadBundle;

    use crate::{models::RobotModel, workspaces::robot::object};

    #[derive(Default)]
    pub(crate) struct Inventory {
        pub(super) order: super::cost::Order,
        pub(super) extras: super::extras::Extras,
        pub total: usize,
        pub vex: usize,
        pub sheets: usize,
        pub rows: Vec<Row>,
    }

    pub(crate) struct Row {
        pub kind: &'static str,
        pub label: String,
        pub product: Option<&'static Product>,
        pub count: usize,
        pub index: usize,
        pub assigned: bool,
    }

    impl Row {
        pub fn matches(&self, query: &str) -> bool {
            let text = format!("{} {}", self.kind, self.label).to_ascii_lowercase();
            query
                .split_whitespace()
                .all(|word| text.contains(word) || self.product.is_some_and(|p| p.matches(word)))
        }
    }

    impl Inventory {
        pub(crate) fn build(model: &RobotModel, bundle: &RobotCadBundle) -> Self {
            let mut seen = HashSet::new();
            let mut groups = BTreeMap::new();
            let mut inventory = Self::default();
            for (index, (path, label, detected)) in model.cad_parts().enumerate() {
                let wheel = object::assembly_wheel(bundle, path, detected);
                let path = wheel.map_or(path, |w| w.occurrence.as_slice());
                if !path.is_empty() && !seen.insert(path) {
                    continue;
                }
                let label = wheel.map_or_else(|| label.to_owned(), |w| part_label(&w.name));
                let kind = object::kind_with_fallback(Some(bundle), path, detected);
                let product = object::product(bundle, path, &label, kind);
                let assigned = object::assigned(bundle, path).is_some();
                let sheet = matches!(kind, "Clear sheet" | "Polycarbonate");
                inventory.total += 1;
                inventory.vex += usize::from(product.is_some());
                inventory.sheets += usize::from(sheet);
                // Unmatched objects stay individually actionable, even with identical names.
                let key = (
                    product.is_some(),
                    sheet,
                    kind,
                    label.clone(),
                    product.map(|p| &p.key),
                    (assigned || product.is_none()).then_some(index),
                );
                let row = groups.entry(key).or_insert(Row {
                    kind,
                    label,
                    product,
                    index,
                    assigned,
                    count: 0,
                });
                row.count += 1;
            }
            inventory.extras = super::extras::Extras::build(bundle);
            inventory.rows = groups.into_values().collect();
            inventory.order = super::cost::Order::build(&inventory);
            inventory
        }
    }
}
use gpui::{div, prelude::*};
pub(crate) use inventory::Inventory;
use ozton_robot_model::RobotCadBundle;

use super::{product_picker, SimConfigPanel};
use crate::{models::RobotModel, shell::commands::Command, workspaces::robot::PickedCadPart, Form};

#[derive(Default)]
pub(super) struct Parts {
    cache: Option<(u64, Inventory)>,
    cost_editor: cost_ui::CostEditor,
    query: String,
    page: usize,
}

impl Parts {
    pub(super) fn invalidate(&mut self) {
        self.cache = None;
    }
}

pub(super) fn page(ui: &mut Form, page: &mut usize, count: usize) -> std::ops::Range<usize> {
    const SIZE: usize = 6;
    *page = (*page).min(count.saturating_sub(1) / SIZE);
    if count == 0 {
        ui.weak("No matching parts");
    } else if count > SIZE {
        ui.row(|ui| {
            if ui.enabled_action(*page > 0, "Previous") {
                *page -= 1;
            }
            if ui.enabled_action((*page + 1) * SIZE < count, "Next") {
                *page += 1;
            }
            let start = *page * SIZE;
            ui.weak(format!(
                "{}–{} of {count}",
                start + 1,
                (start + SIZE).min(count)
            ));
        });
    }
    *page * SIZE..((*page + 1) * SIZE).min(count)
}

fn stat(ui: &mut Form, label: &str, value: impl ToString) {
    ui.push(
        div()
            .flex()
            .justify_between()
            .gap_2()
            .child(div().text_color(ui.p.dim).child(label.to_owned()))
            .child(value.to_string()),
    );
}

fn mass(ui: &mut Form, bundle: &RobotCadBundle, simulation: Option<f64>) {
    let mass = bundle.constraints.mass_breakdown;
    ui.section("Weight breakdown", false, |ui| {
        if mass.calculated_total_kg > 0. {
            for (label, kg) in [
                ("VEX components", mass.vex_components_kg),
                ("Aluminum", mass.aluminum_kg),
                ("Steel", mass.steel_kg),
                ("Plastics and gears", mass.plastics_and_gears_kg),
                ("Custom parts", mass.custom_parts_kg),
            ] {
                stat(ui, label, format!("{:.1} g", kg * 1000.));
            }
            ui.separator();
            stat(
                ui,
                "Calculated",
                format!("{:.3} kg", mass.calculated_total_kg),
            );
        }
        if let Some(kg) = mass.onshape_reported_kg {
            stat(ui, "Onshape", format!("{kg:.3} kg"));
        }
        if mass.onshape_mass_missing_count > 0 {
            ui.colored_label(
                ui.p.yellow,
                format!(
                    "Onshape lacks mass for {} parts",
                    mass.onshape_mass_missing_count
                ),
            );
        }
        if let Some(kg) = simulation {
            stat(ui, "Simulation", format!("{kg:.3} kg"));
        }
    });
}

impl SimConfigPanel {
    pub(crate) fn parts_ui(
        &mut self,
        ui: &mut Form,
        model: Option<&RobotModel>,
        prices: &mut cost::Prices,
    ) -> bool {
        self.named_bands(ui);
        let (Some(bundle), Some(model)) = (&self.bundle, model) else {
            ui.weak("Load a CAD assembly to view its parts.");
            return false;
        };
        let parts = &mut self.parts;
        if parts
            .cache
            .as_ref()
            .is_none_or(|(revision, _)| *revision != self.revision)
        {
            parts.cache = Some((self.revision, Inventory::build(model, bundle)));
        }
        let (_, inventory) = parts.cache.as_ref().unwrap();
        ui.stack(|ui| {
            ui.heading(format!(
                "{} parts · {:.3} kg",
                inventory.total, bundle.constraints.total_mass_kg
            ));
            ui.weak("Imported CAD assembly");
            stat(ui, "VEX matches", inventory.vex);
            stat(ui, "Sheets", inventory.sheets);
            stat(
                ui,
                "Other / unidentified",
                inventory.total - inventory.vex - inventory.sheets,
            );
        });
        let changed = parts.cost_editor.show(ui, &inventory.order, prices);
        mass(
            ui,
            bundle,
            self.spec.as_ref().map(|spec| spec.physics.mass_kg),
        );
        inventory.extras.show(ui);
        if ui.text(&mut parts.query, "Filter parts by name or SKU") {
            parts.page = 0;
        }
        let query = parts.query.to_ascii_lowercase();
        let rows: Vec<_> = inventory
            .rows
            .iter()
            .filter(|r| query.is_empty() || r.matches(&query))
            .collect();
        let range = page(ui, &mut parts.page, rows.len());
        for row in &rows[range] {
            ui.scope(row.index, |ui| {
                ui.separator();
                ui.strong(format!("{} × {}", row.count, row.label));
                if let Some(product) = row.product {
                    if product.is_family() {
                        ui.weak(format!("VEX · {} family", product.kind));
                    } else if !row.label.contains(&product.name) {
                        ui.weak(&product.name);
                    }
                    ui.row(|ui| {
                        product_picker::store_button(ui, product);
                        if let Some(sku) = product.skus.first() {
                            if !row.label.contains(sku) {
                                ui.weak(sku);
                            }
                        }
                        if let Some(kg) = product.mass_kg {
                            ui.weak(format!("{:.1} g each", kg * 1000.));
                        }
                    });
                }
                if row.product.is_none() || row.assigned {
                    let Some(hit) = model.part_at(row.index) else {
                        return;
                    };
                    ui.row(|ui| {
                        ui.weak(if row.assigned { "Assigned" } else { row.kind });
                        let part = PickedCadPart::from_hit(Some(bundle), hit);
                        ui.command_button(
                            true,
                            false,
                            "Inspect",
                            Command::SelectCadPart(part.into()),
                        );
                    });
                }
            });
        }
        changed
    }
}
