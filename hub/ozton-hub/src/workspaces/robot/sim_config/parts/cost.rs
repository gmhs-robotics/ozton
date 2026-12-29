//! Aggregate the entire robot by orderable SKU before rounding to packages.
//! User prices live in desktop preferences, never in the assembly or simulation.
use std::collections::BTreeMap;

use ozton_onshape_import::vex_catalog::products::{
    prices::{Contents, Offer},
    Product,
};

use super::inventory::Inventory;

pub(super) type Prices = BTreeMap<String, u32>;

pub(super) struct Line {
    pub key: String,
    pub label: String,
    pub product: Option<&'static Product>,
    pub offer: Option<Offer>,
    pub quantity: usize,
    pub packages: usize,
    pub description: String,
}

impl Line {
    pub fn price(&self, prices: &Prices) -> Option<u32> {
        prices
            .get(&self.key)
            .copied()
            .or_else(|| self.offer.map(|o| o.cents))
    }

    pub fn subtotal(&self, prices: &Prices) -> Option<u128> {
        Some(self.packages as u128 * u128::from(self.price(prices)?))
    }
}

#[derive(Default)]
struct Demand {
    count: usize,
    variants: BTreeMap<u8, (usize, usize)>,
    cuts: Vec<u32>,
    links: usize,
}

impl Demand {
    fn add(&mut self, qty: usize, offer: Option<Offer>) {
        self.count += qty;
        match offer.map(|o| o.contents) {
            Some(Contents::Kit { slot, per_kit }) => {
                self.variants.entry(slot).or_insert((0, per_kit)).0 += qty
            }
            Some(Contents::Stock { cut, .. }) => self.cuts.extend(std::iter::repeat_n(cut, qty)),
            Some(Contents::Chain { links, .. }) => self.links += qty * links,
            _ => {}
        }
    }

    fn order(mut self, offer: Option<Offer>) -> (usize, String) {
        match offer.map(|o| o.contents) {
            Some(Contents::Kit { .. }) => {
                let kits = self
                    .variants
                    .values()
                    .map(|&(qty, size)| qty.div_ceil(size))
                    .max()
                    .unwrap_or(0);
                (kits, format!("{} parts · mixed kit", self.count))
            }
            Some(Contents::Stock {
                length, per_pack, ..
            }) => {
                // First-fit decreasing, with no allowance for saw kerf.
                self.cuts.sort_unstable_by(|a, b| b.cmp(a));
                let mut remaining = Vec::<u32>::new();
                for cut in self.cuts {
                    if let Some(space) = remaining.iter_mut().find(|space| **space >= cut) {
                        *space -= cut;
                    } else {
                        remaining.push(length - cut);
                    }
                }
                let sticks = remaining.len();
                (
                    sticks.div_ceil(per_pack),
                    format!("{sticks} stock lengths · {per_pack}/pack"),
                )
            }
            Some(Contents::Chain { per_pack, .. }) => (
                self.links.div_ceil(per_pack),
                format!("{} links · {per_pack}/pack", self.links),
            ),
            Some(Contents::Pack(size)) if size > 1 => (
                self.count.div_ceil(size),
                format!("{} needed · {size}/pack", self.count),
            ),
            _ => (self.count, format!("{} needed · priced each", self.count)),
        }
    }
}

#[derive(Default)]
pub(super) struct Order {
    pub lines: Vec<Line>,
}

impl Order {
    pub fn build(inventory: &Inventory) -> Self {
        let cad = inventory
            .rows
            .iter()
            .map(|row| (row.label.as_str(), row.count, row.product));
        let extras = inventory
            .extras
            .items
            .iter()
            .map(|(&label, &(qty, p))| (label, qty, p));
        Self::group(cad.chain(extras))
    }

    fn group<'a>(items: impl Iterator<Item = (&'a str, usize, Option<&'static Product>)>) -> Self {
        let mut orders = BTreeMap::new();
        for (label, qty, product) in items {
            let offer = product.and_then(|p| p.offer(label));
            let (key, name) = match (offer, product) {
                (Some(o), Some(p)) => {
                    let name = match o.sku {
                        "276-2169" => "Standard Gear Kit",
                        "276-8823" => "2\" 30A Hubbed Compression Wheels",
                        _ if p.kind == "Standoff" => label,
                        _ => &p.name,
                    };
                    (format!("pack/{}", o.sku), name)
                }
                // Keep unpriced variants separate, including different cut parts
                // or CAD objects that only match a product family.
                _ => (
                    format!(
                        "each/{}/{}",
                        product.map_or("custom", |p| &p.key),
                        label.to_lowercase()
                    ),
                    label,
                ),
            };
            let (_, _, _, demand) =
                orders
                    .entry(key)
                    .or_insert((name, product, offer, Demand::default()));
            demand.add(qty, offer);
        }
        let mut lines: Vec<_> = orders
            .into_iter()
            .map(|(key, (name, product, offer, demand))| {
                let quantity = demand.count;
                let (packages, description) = demand.order(offer);
                Line {
                    key,
                    label: name.to_owned(),
                    product,
                    offer,
                    quantity,
                    packages,
                    description,
                }
            })
            .collect();
        lines.sort_by(|a, b| (a.offer.is_some(), &a.label).cmp(&(b.offer.is_some(), &b.label)));
        Self { lines }
    }

    pub fn total(&self, prices: &Prices) -> (u128, usize) {
        let (mut total, mut missing) = (0, 0);
        for line in &self.lines {
            match line.subtotal(prices) {
                Some(cents) => total += cents,
                None => missing += line.quantity,
            }
        }
        (total, missing)
    }
}

#[cfg(test)]
mod tests;
