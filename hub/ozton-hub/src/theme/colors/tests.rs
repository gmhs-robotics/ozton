use super::*;

#[test]
fn pad_colors_inherit_and_round_trip_independently_of_status_colors() {
    let legacy = toml::from_str("green = '#115511'").unwrap();
    let custom = toml::from_str("pad_a = '#F0C'\npad_triangle = '#00FFBB'").unwrap();
    for light in [false, true] {
        let base = ThemeColors::fallback(light);
        let inherited = base.merge_partial(&legacy).unwrap();
        assert_eq!(inherited.get(ColorKey::PadA), base.get(ColorKey::PadA));
        let changed = inherited.merge_partial(&custom).unwrap();
        let encoded = toml::to_string(&changed.to_partial()).unwrap();
        let decoded = base
            .merge_partial(&toml::from_str(&encoded).unwrap())
            .unwrap();
        assert_eq!(decoded, changed);
        let p = decoded.to_palette(light);
        assert_eq!(p.green, rgb(0x115511));
        assert_eq!(p.pad_a, rgb(0xFF00CC));
        assert_eq!(p.pad_triangle, rgb(0x00FFBB));
    }
}
