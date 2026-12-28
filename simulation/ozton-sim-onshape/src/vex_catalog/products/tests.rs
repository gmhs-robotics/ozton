use super::*;

#[test]
fn catalog_covers_existing_vex_stock_without_adding_physics() {
    let mut keys = std::collections::HashSet::new();
    for p in all() {
        assert!(keys.insert(&p.key), "{}", p.key);
        assert!(p.store_link().1.starts_with("https://www.vexrobotics.com/"));
        for sku in &p.skus {
            assert_eq!(by_sku(sku).unwrap().key, p.key);
            assert!(p.matches(sku));
        }
    }
    for p in PARTS {
        for sku in p.skus {
            assert!(by_sku(sku).is_some(), "{sku}");
        }
    }
    for &(sku, kind, _) in stock::ACCESSORIES.iter().chain(stock::STRUCTURE) {
        assert_eq!(identify(sku, kind).unwrap().key, sku);
    }
    assert!(by_key("cartridge/green").is_some());
    assert!(by_key("sheet/polycarbonate").is_none());
    assert!(by_key("bands/office_depot32_crepe").is_none());
}

#[test]
fn variant_and_family_are_distinct() {
    let flex = identify(
        "Toggle <1> / 2\" 30A Straight Flex Wheel (217-6353) <1>",
        "Wheel",
    )
    .unwrap();
    assert!(flex.matches("30a flex 276-8823"));
    assert!(flex.store_link().1.ends_with("compression-wheels.html"));
    assert!(
        identify("VEX Shaft Collar", "Shaft collar")
            .unwrap()
            .skus
            .is_empty()
    );
    assert_eq!(
        identify("VEX Steel Shaft Collar", "Shaft collar")
            .unwrap()
            .key,
        "276-6103"
    );
    assert_eq!(
        identify("VersaHex modified", "VersaHex adapter")
            .unwrap()
            .key,
        "217-8004"
    );
    assert_eq!(
        identify("V5 Robot Radio Mount (276-4831)", "Mount")
            .unwrap()
            .kind,
        "Mount"
    );
    assert!(identify("Other (276-4810)", "Unidentified").is_none());
    assert!(identify("Plate", "Polycarbonate").is_none());
}

#[test]
fn dimensions_and_material_identify_unambiguous_variants() {
    assert!(
        by_sku("276-6103")
            .unwrap()
            .matches("VEX steel collar 2766103")
    );
    assert_eq!(
        identify("2\" Flex Wheel 30A", "Wheel").unwrap().key,
        "flex/flex_2_0_30a"
    );
    assert_eq!(
        identify(
            "2.75\" Anti-Static Omni-Directional Wheel (220mm Travel)",
            "Wheel"
        )
        .unwrap()
        .key,
        "wheel/omni_2_75"
    );
    assert!(identify("Omni Wheel", "Wheel").unwrap().is_family());
    assert!(
        identify("3.6\" Flex Wheel 30A", "Wheel")
            .unwrap()
            .is_family()
    );
}
