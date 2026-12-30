//! Robot parts and mass accounting, shared with the viewport's object inspector.
mod cost;
mod cost_ui;
mod extras;
mod inventory;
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
    ui.card_section("Weight breakdown", false, |ui| {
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
        ui.panel(|ui| {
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
