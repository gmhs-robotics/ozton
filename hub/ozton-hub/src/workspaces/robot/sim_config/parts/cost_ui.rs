//! Purchase estimates use the unfiltered order, including items outside CAD.
use ozton_onshape_import::vex_catalog::products::prices::{Contents, AS_OF};

use super::{
    cost::{Line, Order, Prices},
    page, product_picker, stat,
};
use crate::Form;

#[derive(Default)]
pub(super) struct CostEditor {
    page: usize,
    query: String,
    editing: Option<String>,
    input: String,
}

fn money(cents: u128) -> String {
    let dollars = (cents / 100).to_string();
    let mut value = String::from("$");
    for (index, digit) in dollars.chars().enumerate() {
        if index > 0 && (dollars.len() - index).is_multiple_of(3) {
            value.push(',');
        }
        value.push(digit);
    }
    format!("{value}.{:02}", cents % 100)
}

fn parse_price(text: &str) -> Option<u32> {
    let amount = text.trim();
    let amount = amount.strip_prefix('$').unwrap_or(amount);
    let (dollars, fraction) = amount.split_once('.').unwrap_or((amount, ""));
    if (dollars.is_empty() && fraction.is_empty())
        || fraction.len() > 2
        || !dollars
            .bytes()
            .chain(fraction.bytes())
            .all(|b| b.is_ascii_digit())
    {
        return None;
    }
    format!("{dollars}{fraction:0<2}").parse().ok()
}

impl CostEditor {
    pub fn show(&mut self, ui: &mut Form, order: &Order, prices: &mut Prices) -> bool {
        let (total, missing) = order.total(prices);
        let title = if missing > 0 {
            "Priced subtotal"
        } else {
            "Estimated total"
        };
        ui.panel(|ui| {
            stat(ui, title, money(total));
            if missing > 0 {
                let message = if missing == 1 {
                    "1 item needs a price".to_owned()
                } else {
                    format!("{missing} items need prices")
                };
                ui.colored_label(ui.p.yellow, message);
            }
            ui.weak(format!("VEX US · {AS_OF} · before tax and shipping"));
        });
        let mut changed = false;
        ui.card_section("Purchase breakdown", false, |ui| {
            ui.weak("Whole packs include extras. Cuts reuse offcuts and assume no saw loss.");
            ui.weak("Prices apply to all robots in Ozton.");
            if ui.text(&mut self.query, "Find a purchase by name or SKU") {
                self.page = 0;
            }
            let query = self.query.trim().to_ascii_lowercase();
            let matches: Vec<_> = order
                .lines
                .iter()
                .filter(|line| {
                    query.is_empty()
                        || line.label.to_ascii_lowercase().contains(&query)
                        || line.offer.is_some_and(|o| o.sku.contains(&query))
                        || line.product.is_some_and(|p| p.matches(&query))
                })
                .collect();
            let range = page(ui, &mut self.page, matches.len());
            for line in &matches[range] {
                ui.scope(&line.key, |ui| {
                    ui.separator();
                    changed |= self.line(ui, line, prices);
                });
            }
        });
        changed
    }

    fn line(&mut self, ui: &mut Form, line: &Line, prices: &mut Prices) -> bool {
        ui.strong(&line.label);
        if let Some(offer) = line.offer {
            ui.weak(format!("{} · {}", offer.sku, line.description));
        } else {
            ui.weak(&line.description);
        }
        let price = line.price(prices);
        if let Some(cents) = price {
            stat(
                ui,
                &format!("{} × {}", line.packages, money(cents.into())),
                money(line.subtotal(prices).unwrap()),
            );
        } else {
            ui.colored_label(ui.p.yellow, "Missing price");
        }
        let custom = prices.contains_key(&line.key);
        let editing = self.editing.as_ref() == Some(&line.key);
        ui.row(|ui| {
            if let Some(product) = line.product {
                product_picker::store_button(ui, product);
            }
            if !editing
                && ui.button(if price.is_some() {
                    "Edit price"
                } else {
                    "Set price"
                })
            {
                self.editing = Some(line.key.clone());
                self.input = price.map_or_else(String::new, |cents| {
                    format!("{}.{:02}", cents / 100, cents % 100)
                });
            }
            if custom {
                ui.weak("Custom");
            }
        });
        if !editing {
            return false;
        }
        let unit = match line.offer.map(|o| o.contents) {
            None | Some(Contents::Pack(1)) => "item",
            Some(Contents::Kit { .. }) => "kit",
            _ => "pack",
        };
        ui.label(format!("USD per {unit} · all robots"));
        if line.offer.is_none() {
            ui.weak("Applies to matching part names.");
        }
        ui.text(&mut self.input, "0.00");
        let parsed = parse_price(&self.input);
        if parsed.is_none() && !self.input.is_empty() {
            ui.colored_label(
                ui.p.yellow,
                "Enter a nonnegative USD price with up to two decimals.",
            );
        }
        ui.row(|ui| {
            if ui.enabled_action(parsed.is_some(), "Apply") {
                prices.insert(line.key.clone(), parsed.unwrap());
                self.editing = None;
                return true;
            }
            if custom && ui.button("Reset") {
                prices.remove(&line.key);
                self.editing = None;
                return true;
            }
            if ui.button("Cancel") {
                self.editing = None;
            }
            false
        })
    }
}

#[test]
fn prices_are_exact_cents() {
    assert_eq!(money(170847), "$1,708.47");
    for (input, cents) in [("$12.49", 1249), ("0", 0), (" 9.5 ", 950), (".09", 9)] {
        assert_eq!(parse_price(input), Some(cents));
    }
    for invalid in [
        "",
        ".",
        "-1",
        "$$1",
        "0.009",
        "NaN",
        "1e2",
        "1.0.0",
        "99999999999",
    ] {
        assert_eq!(parse_price(invalid), None);
    }
}
