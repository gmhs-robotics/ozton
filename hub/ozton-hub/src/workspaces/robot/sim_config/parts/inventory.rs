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
