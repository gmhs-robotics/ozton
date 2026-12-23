use super::{FlexWheel, INCH_M};

// Old straight Flex Wheels and https://www.vexrobotics.com/compression-wheels.html
// VEX relabeled medium 45A stock as 40A. A measured override always wins.
fn product(label: &str) -> Option<(f64, u8)> {
    label
        .split(|c: char| !c.is_ascii_digit() && c != '-')
        .find_map(|sku| {
            Some(match sku.trim_matches('-') {
                "217-6350" | "276-8877" => (1.625, 30),
                "217-6351" | "276-8878" => (1.625, 40),
                "217-6352" | "276-8879" => (1.625, 60),
                "217-6353" | "276-8880" | "276-8823" => (2., 30),
                "217-6354" | "276-8881" => (2., 40),
                "217-6355" | "276-8882" => (2., 60),
                "217-6447" => (3., 30),
                "217-6448" => (3., 40),
                "217-6449" => (3., 60),
                "217-6450" => (4., 30),
                "217-6451" => (4., 40),
                "217-6452" => (4., 60),
                _ => return None,
            })
        })
}

impl FlexWheel {
    pub fn catalog_radius_m(label: &str) -> Option<f64> {
        product(label).map(|(d, _)| d * INCH_M / 2.)
    }

    pub fn is_family(label: &str) -> bool {
        let name = label.to_ascii_lowercase();
        (name.contains("wheel") && (name.contains("flex") || name.contains("compression")))
            || product(label).is_some()
    }

    pub fn detect(label: &str) -> Option<Self> {
        if !Self::is_family(label) {
            return None;
        }
        let lower = label.to_ascii_lowercase();
        let words: Vec<_> = lower
            .split(|c: char| !c.is_ascii_alphanumeric())
            .filter(|s| !s.is_empty())
            .collect();
        let marked = words.iter().enumerate().find_map(|(i, word)| {
            let value = word
                .strip_suffix('a')
                .or_else(|| {
                    (matches!(words.get(i + 1), Some(&"a" | &"durometer" | &"shore"))
                        || matches!(
                            i.checked_sub(1).and_then(|j| words.get(j)),
                            Some(&"durometer" | &"shore" | &"a")
                        ))
                    .then_some(*word)
                })?
                .parse::<u8>()
                .ok()?;
            Self::RANGE.contains(&value).then_some(value)
        });
        // Retain the original marking on older medium wheels.
        let shore_a = marked.or_else(|| product(label).map(|(_, s)| s))?;
        Some(Self {
            shore_a,
            rubber_volume_m3: None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn flex_products_and_explicit_markings() {
        for (label, shore) in [
            ("217-6353", 30),
            ("276-8878", 40),
            ("276-8882", 60),
            ("Flex Wheel 45A (217-6354)", 45),
            ("Compression Wheel, 30 Durometer", 30),
            ("Flex wheel Shore A 55", 55),
            ("Compression wheel 60 A", 60),
        ] {
            assert_eq!(FlexWheel::detect(label).unwrap().shore_a, shore, "{label}");
        }
        for label in ["Flex Wheel 2 in", "Omni wheel 30A", "Flex wheel 90A"] {
            assert!(FlexWheel::detect(label).is_none());
        }
        assert_ne!(
            FlexWheel::key(&["a/b".into()]),
            FlexWheel::key(&["a".into(), "b".into()])
        );
    }
}
