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
mod tests {
    use ozton_onshape_import::vex_catalog::products::by_sku;

    use super::*;
    use crate::app::preferences::Preferences;

    #[test]
    fn one_global_price_survives_restart_and_applies_across_robots() {
        let nut = by_sku("275-1027");
        let first = Order::group([("Nut", 98, nut), ("Manually assigned", 20, nut)].into_iter());
        let other = Order::group([("Nylock", 25, nut)].into_iter());
        assert_eq!(first.lines.len(), 1);
        assert_eq!(first.total(&Prices::new()), (998, 0));
        let mut prefs: Preferences = serde_json::from_str("{}").unwrap();
        prefs
            .part_prices_usd_cents
            .insert(first.lines[0].key.clone(), 425);
        let saved = serde_json::to_string(&prefs).unwrap();
        let mut reloaded: Preferences = serde_json::from_str(&saved).unwrap();
        assert_eq!(first.total(&reloaded.part_prices_usd_cents), (850, 0));
        assert_eq!(other.total(&reloaded.part_prices_usd_cents), (425, 0));
        reloaded.part_prices_usd_cents.remove(&other.lines[0].key);
        assert_eq!(first.total(&reloaded.part_prices_usd_cents), (998, 0));
    }

    #[test]
    fn mixed_kits_use_the_most_constrained_size() {
        let spacer = by_sku("275-1066");
        let order = Order::group(
            [
                ("1/4\" spacer", 6, spacer),
                ("1/2\" spacer", 12, spacer),
                ("1/4\" nylon spacer", 16, spacer),
                ("36T", 4, by_sku("276-2169-002")),
                ("84T", 2, by_sku("276-2169-004")),
            ]
            .into_iter(),
        );
        assert_eq!(order.lines.len(), 2);
        assert_eq!(order.total(&Prices::new()), (3 * 629 + 1599, 0));
    }

    #[test]
    fn stock_is_cut_before_rounding_and_chains_use_link_count() {
        let shaft = by_sku("276-7465");
        let order = Order::group(
            [
                ("15\" HS shaft", 2, shaft),
                ("9\" shaft", 2, shaft),
                ("35 Link Chain", 5, by_sku("276-2172")),
                ("2\" Long Standoff", 3, by_sku("276-2013")),
                ("1\" Long Standoff", 6, by_sku("276-2013")),
            ]
            .into_iter(),
        );
        assert_eq!(
            order.total(&Prices::new()),
            (1899 + 2 * 3089 + 999 + 499, 0)
        );
    }

    #[test]
    fn missing_prices_stay_visible_until_explicitly_covered() {
        let order = Order::group(
            [
                ("Left panel", 3, None),
                ("Unspecified chain", 1, by_sku("276-2172")),
                ("V5 Brain", 1, by_sku("276-4810")),
            ]
            .into_iter(),
        );
        let mut prices = Prices::new();
        assert_eq!(order.total(&prices), (38499, 4));
        prices.insert(order.lines[0].key.clone(), 125);
        prices.insert(order.lines[1].key.clone(), 0);
        assert_eq!(order.total(&prices), (38499 + 375, 0));
    }

    #[test]
    fn drivetrain_includes_configured_extras_and_uses_global_catalog() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/robot.ozton");
        let bundle = ozton_robot_model::RobotCadBundle::load_file(&dir, None).unwrap();
        let model = crate::models::RobotModel::load_sim(
            &bundle.compile().unwrap(),
            &bundle.meshes_path(),
            None,
        )
        .unwrap();
        let inventory = Inventory::build(&model, &bundle);
        let lines = &inventory.order.lines;
        let ordered = |sku: &str| {
            lines
                .iter()
                .find(|l| l.offer.is_some_and(|offer| offer.sku == sku))
                .map(|l| l.packages)
        };
        assert_eq!(ordered("276-4811"), Some(1));
        assert_eq!(ordered("276-4840"), Some(4));
        assert_eq!(ordered("276-4842"), Some(2));
        assert_eq!(ordered("276-6103"), Some(1));
    }

    #[test]
    fn prices_follow_the_purchase_sku_and_reject_ambiguous_dimensions() {
        let flex = by_sku("217-6353").unwrap().offer("Flex wheel").unwrap();
        assert_eq!(flex.sku, "276-8823");
        let chain = by_sku("276-2172").unwrap();
        assert!(chain.offer("0 link chain").is_none());
        assert!(chain.offer("18446744073709551615 Link Chain").is_none());
        let channel = by_sku("276-2289").unwrap();
        assert!(channel.offer("1 x 2 x 1 x 35 Aluminum C-Channel").is_some());
        assert!(channel.offer("1 x 2 x 1 x 36 Aluminum C-Channel").is_none());
        assert!(channel
            .offer("1 x 2 x 1 x 1.75 Aluminum C-Channel")
            .is_none());
        assert!(by_sku("217-8004").unwrap().offer("VersaHex").is_none());
    }
}
