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
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let bundle = ozton_robot_model::RobotCadBundle::load_from_dir(&dir, None).unwrap();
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
