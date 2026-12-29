//! Searchable purchasing identities for existing VEX hardware and CAD accessories.
//! Selecting a product never creates a new physics component.
mod hardware;
pub mod prices;
mod stock;
use std::sync::OnceLock;

use ozton_robot_model::{MotorGearset, hardware::PARTS};

use super::{Component, mechanical::part_numbers, resolve, stock_component};

#[derive(Debug)]
pub struct Product {
    pub key: String,
    pub kind: &'static str,
    pub name: String,
    pub skus: Vec<&'static str>,
    pub mass_kg: Option<f64>,
    search: String,
    page: Option<&'static str>,
}

impl Product {
    fn new(kind: &'static str, name: String, skus: Vec<&'static str>) -> Self {
        let sku = skus.first().copied().unwrap_or_default();
        Self {
            key: if sku.is_empty() {
                format!("family/{kind}")
            } else {
                sku.to_owned()
            },
            search: format!(
                "vex {kind} {name} {} {}",
                skus.join(" "),
                skus.join(" ").replace('-', "")
            )
            .to_ascii_lowercase(),
            page: stock::page(kind, sku),
            kind,
            name,
            skus,
            mass_kg: None,
        }
    }

    pub fn is_family(&self) -> bool {
        self.skus.is_empty() && self.kind == self.name
    }

    pub fn matches(&self, query: &str) -> bool {
        query
            .split_whitespace()
            .all(|word| self.search.contains(&word.to_ascii_lowercase()))
    }

    pub fn store_link(&self) -> (&'static str, String) {
        if let Some(slug) = self.page {
            (
                "Shop VEX",
                format!("https://www.vexrobotics.com/{slug}.html"),
            )
        } else {
            let term = self
                .skus
                .first()
                .copied()
                .unwrap_or(self.kind)
                .replace(' ', "+");
            (
                "Find on VEX",
                format!("https://www.vexrobotics.com/catalogsearch/result/?q={term}"),
            )
        }
    }
}

pub(super) fn accessory_kind(sku: &str) -> Option<&'static str> {
    stock::ACCESSORIES
        .iter()
        .find(|row| row.0 == sku)
        .map(|row| row.1)
}

pub fn all() -> &'static [Product] {
    static PRODUCTS: OnceLock<Vec<Product>> = OnceLock::new();
    PRODUCTS.get_or_init(|| {
        let mut products: Vec<_> = PARTS.iter().filter_map(hardware::product).collect();
        for &(sku, kind, name) in stock::ACCESSORIES.iter().chain(stock::STRUCTURE) {
            let mut product = Product::new(kind, name.into(), vec![sku]);
            if sku == "276-6103" {
                product.search.push_str(" steel");
            }
            products.push(product);
        }
        products.push(Product::new("Brain", "VEX Cortex".into(), vec!["276-2194"]));
        // Names alone can identify a family without proving a specific size or kit.
        for kind in [
            "Motor",
            "Wheel",
            "Gear",
            "Sensor",
            "Shaft collar",
            "Sprocket",
            "Chain",
            "Shaft adapter",
            "Gear insert",
            "Shaft insert",
            "Sprocket insert",
            "Insert",
            "Adapter",
            "Wheel hub",
            "Bearing",
            "Spacer",
            "Washer",
            "Nut",
            "Standoff",
            "Angle",
            "Screw",
            "Bolt",
            "Rivet",
            "Retainer",
            "Connector pin",
            "Battery clip",
            "Angle bracket",
            "Flat bar",
            "Bracket",
            "Mount",
            "Gusset",
            "Plate",
        ] {
            products.push(Product::new(kind, kind.into(), vec![]));
        }
        products.sort_by(|a, b| (a.kind, &a.name).cmp(&(b.kind, &b.name)));
        products
    })
}

pub fn by_key(key: &str) -> Option<&'static Product> {
    all().iter().find(|p| p.key == key)
}

pub fn by_sku(sku: &str) -> Option<&'static Product> {
    all().iter().find(|p| p.skus.contains(&sku))
}

/// Handle bare stock numbers and labeled rubber bands without changing CAD physics.
pub fn stock_kind(label: &str) -> Option<&'static str> {
    let leaf = label.rsplit(" / ").next()?;
    part_numbers(leaf, "")
        .find_map(by_sku)
        .filter(|p| p.kind == "Rubber band" || p.skus.contains(&leaf.trim()))
        .map(|p| p.kind)
}

pub fn identify(label: &str, kind: &str) -> Option<&'static Product> {
    let leaf = label.rsplit(" / ").next()?;
    let compatible = |p: &&Product| p.kind == kind;
    if let Some(product) = part_numbers(leaf, "").filter_map(by_sku).find(compatible) {
        return Some(product);
    }
    let lower = leaf.to_ascii_lowercase();
    let (component, exact) = resolve(leaf, "", None);
    let sku = match component {
        Component::Motor(MotorGearset::Exp) => Some("276-4842"),
        Component::Motor(_) => Some("276-4840"),
        Component::Brain if lower.contains("cortex") => Some("276-2194"),
        Component::Wheel(surface, _) => hardware::wheel_sku(&lower, surface),
        Component::Gear(..) if lower.contains("strength") || lower.contains("standard") => PARTS
            .iter()
            .find(|part| {
                part.family == "gear" && stock_component(part, "", false) == Some(component)
            })
            .and_then(|p| p.skus.first().copied()),
        _ => exact.and_then(|p| p.skus.first().copied()),
    };
    if let Some(product) = sku.and_then(by_sku).filter(compatible) {
        return Some(product);
    }
    if kind == "Shaft collar" && lower.trim_start_matches("vex ") == "steel shaft collar" {
        return by_sku("276-6103");
    }
    if kind == "Brain" {
        return by_key("device/brain");
    }
    let mut candidates = all().iter().filter(compatible);
    let first = candidates.next()?;
    if candidates.next().is_none() {
        return Some(first);
    }
    let name = lower.trim_start_matches("vex ");
    all()
        .iter()
        .filter(compatible)
        .find(|p| p.name.eq_ignore_ascii_case(name))
        .or_else(|| all().iter().filter(compatible).find(|p| p.skus.is_empty()))
}

#[cfg(test)]
mod tests;
