use ozton_sim_core::{
    engineering::{gear, recognition, wheel},
    spec::INCH_M,
};

use super::{Component, GearSeries, SpurGear, V, WheelSize, WheelSurfaceKind};

pub(super) fn part_numbers<'a>(
    name: &'a str,
    part_number: &'a str,
) -> impl Iterator<Item = &'a str> {
    [part_number, name]
        .into_iter()
        .flat_map(|s| s.split(|c: char| !c.is_ascii_digit() && c != '-'))
        .map(|s| s.trim_matches('-'))
        .filter(|s| !s.is_empty())
}

pub(crate) fn wheel_by_sku(name: &str, part_number: &str) -> Option<WheelSize> {
    part_numbers(name, part_number).find_map(WheelSize::by_sku)
}

// Accept fractional CAD labels and user-defined diameters without rounding
// custom wheels into the nearest product size.
fn diameter_inches(s: &str) -> Option<f64> {
    let normalized = s
        .replace(['″', '”'], "\"")
        .replace('⅝', ".625")
        .replace(" 5/8", ".625")
        .replace("-5/8", ".625")
        .replace('½', ".5")
        .replace(" 1/2", ".5")
        .replace("-1/2", ".5")
        .replace('¾', ".75")
        .replace('¼', ".25")
        .replace(" 3/4", ".75")
        .replace("-3/4", ".75")
        .replace(" 1/4", ".25")
        .replace("-1/4", ".25");
    for (start, _) in normalized.match_indices(|c: char| c.is_ascii_digit()) {
        if start > 0
            && normalized[..start].ends_with(|c: char| c.is_ascii_digit() || matches!(c, '.' | '/'))
        {
            continue;
        }
        let rest = &normalized[start..];
        let end = rest
            .find(|c: char| !c.is_ascii_digit() && c != '.')
            .unwrap_or(rest.len());
        let suffix = rest[end..].trim_start();
        let unit = suffix
            .trim_start_matches('-')
            .split(|c: char| !c.is_ascii_alphabetic())
            .next();
        if (suffix.starts_with('"')
            || matches!(unit, Some("in" | "inch" | "inches"))
            || matches!(&rest[..end], "2.75" | "3.25"))
            && let Ok(value) = rest[..end].parse::<f64>()
            && value > 0.
            && value.is_finite()
        {
            return Some(value);
        }
    }
    None
}

pub(super) fn recognize(s: &str, dimensions: Option<V>) -> Option<Component> {
    let has = |keys: &[&str]| keys.iter().any(|key| s.contains(key));
    let mut size = dimensions.unwrap_or_default();
    size.sort_by(f64::total_cmp);
    let [_thin, mid, d] = size;
    let round = d > 0.0 && (mid - d).abs() < 0.0025;

    // Unsupported mechanisms must not silently acquire spur or omni dynamics.
    if has(&recognition::UNSUPPORTED) {
        return None;
    }
    use ozton_sim_core::components::wheel::FlexWheel;
    if FlexWheel::is_family(s) {
        let radius = FlexWheel::catalog_radius_m(s)
            .or_else(|| round.then_some(d / 2.))
            .or_else(|| diameter_inches(s).map(|d| d * INCH_M / 2.))?;
        return Some(Component::Wheel(WheelSurfaceKind::Traction, radius));
    }
    if has(&wheel::ALIASES) {
        let radius = diameter_inches(s)
            .map(|d| d * INCH_M / 2.)
            .unwrap_or_else(|| {
                if round {
                    d * 0.5
                } else {
                    wheel::FALLBACK_DIAMETER_IN * INCH_M / 2.
                }
            });
        let kind = if has(&wheel::TRACTION_ALIASES) && !has(&wheel::OMNI_ALIASES) {
            WheelSurfaceKind::Traction
        } else {
            WheelSurfaceKind::Omni
        };
        return Some(Component::Wheel(kind, radius));
    }

    let teeth = s
        .split(|c: char| !c.is_ascii_digit())
        .filter_map(|v| v.parse::<u16>().ok());
    if (has(&["gear"])
        || s.split_whitespace()
            .any(|w| w.ends_with('t') && w[..w.len() - 1].parse::<u16>().is_ok()))
        && let Some(t) = teeth.into_iter().find(|t| SpurGear::known_teeth(*t))
    {
        let series = if has(&["v2"]) && has(&gear::HIGH_STRENGTH_ALIASES) {
            GearSeries::HighStrengthV2
        } else if has(&gear::HIGH_STRENGTH_ALIASES) {
            GearSeries::HighStrength
        } else {
            GearSeries::LowStrength
        };
        return Some(Component::Gear(series, t));
    }

    None
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn compression_and_flex_sizes_from_sku_and_label() {
        for (label, diameter) in [
            ("276-8823", 2.),
            ("276-8877", 1.625),
            ("217-6450", 4.),
            ("1-5/8 inch compression wheel", 1.625),
        ] {
            let Some(Component::Wheel(WheelSurfaceKind::Traction, r)) = recognize(label, None)
            else {
                panic!("{label}")
            };
            assert!((2. * r - diameter * INCH_M).abs() < 1e-9);
        }
    }

    #[test]
    fn flex_tread_is_not_an_omniwheel() {
        assert!(matches!(
            recognize("2 inch 30a straight flex wheel", None),
            Some(Component::Wheel(WheelSurfaceKind::Traction, _))
        ));
        assert!(matches!(
            recognize("2 inch omni wheel", None),
            Some(Component::Wheel(WheelSurfaceKind::Omni, _))
        ));
    }
}
