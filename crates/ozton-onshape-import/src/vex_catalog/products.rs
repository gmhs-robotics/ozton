//! Searchable purchasing identities for existing VEX hardware and CAD accessories.
//! Selecting a product never creates a new physics component.
mod hardware {
    use ozton_robot_model::hardware::HardwarePart;

    use super::Product;

    pub(super) fn product(part: &HardwarePart) -> Option<Product> {
        let id = part.id;
        let (kind, name) = match (part.family, id) {
            ("device", "battery") => ("Battery", "V5 Robot Battery".into()),
            ("device", "brain") => ("Brain", "V5 Robot Brain".into()),
            ("device", "radio") => ("Radio", "V5 Robot Radio".into()),
            ("device", "imu") => ("Sensor", "V5 Inertial Sensor".into()),
            ("device", "distance") => ("Sensor", "V5 Distance Sensor".into()),
            ("device", "rotation") => ("Sensor", "V5 Rotation Sensor".into()),
            ("motor", "exp") => ("Motor", "V5 Smart Motor · 5.5W".into()),
            ("motor", "v5") => ("Motor", "V5 Smart Motor · 11W".into()),
            ("cartridge", color) => ("Cartridge", format!("V5 Motor Cartridge · {color}")),
            ("structure", "channel") => ("Channel", "Channel".into()),
            ("structure", "shaft") => ("Shaft", "Shaft".into()),
            ("bands", band) => {
                let (number, material) = band.strip_prefix("vex")?.split_once('_')?;
                (
                    "Rubber band",
                    format!("#{number} Rubber Band · {}", material.to_uppercase()),
                )
            }
            ("gear", gear) => {
                let (series, teeth) = gear.rsplit_once('_')?;
                let style = match series {
                    "hs" => "High Strength",
                    "hs_v2" => "High Strength V2",
                    "standard" => "Standard",
                    _ => return None,
                };
                ("Gear", format!("{} {style} Gear", teeth.to_uppercase()))
            }
            ("wheel" | "flex", id) => {
                let mut fields = id.split('_');
                let style = fields.next()?;
                let mut inches = fields.next()?.to_owned();
                let fraction = fields.next()?;
                if fraction != "0" {
                    inches.push('.');
                    inches.push_str(fraction);
                }
                let variant = match (style, fields.next()) {
                    ("flex", Some(durometer)) => {
                        format!("{} Straight Flex Wheel", durometer.to_uppercase())
                    }
                    ("omni", _) => "Omni-Directional Wheel".into(),
                    ("traction", Some("legacy")) => "Traction Wheel (legacy)".into(),
                    ("traction", _) => "Traction Wheel".into(),
                    _ => return None,
                };
                ("Wheel", format!("{inches}\" {variant}"))
            }
            _ => return None,
        };
        let mut skus = part.skus.to_vec();
        // The hardware table groups the legacy Cortex with V5 for recognition.
        // They have different purchase targets and the V5 mass doesn't apply.
        if id == "brain" {
            skus.retain(|sku| *sku != "276-2194");
        }
        if id == "exp" {
            skus.insert(0, "276-4842");
        }
        let mut product = Product::new(kind, name, skus);
        product.key = format!("{}/{}", part.family, id);
        product.mass_kg = part.mass_kg;
        product
            .search
            .push_str(&format!(" {id} {}", part.aliases.join(" ")));
        Some(product)
    }

    /// Require explicit dimensions. Simulation's fallback radius doesn't identify a product.
    pub(super) fn wheel_sku(
        label: &str,
        surface: ozton_robot_model::WheelSurfaceKind,
    ) -> Option<&'static str> {
        use ozton_robot_model::{components::wheel::FlexWheel, engineering::flex, spec::INCH_M};
        let inches = super::super::mechanical::diameter_inches(label)?;
        if FlexWheel::is_family(label) {
            let wheel = FlexWheel::detect(label)?;
            return flex::SIZES
                .iter()
                .find(|(_, diameter, shore)| {
                    *diameter == inches && u8::try_from(*shore).ok() == Some(wheel.shore_a)
                })
                .map(|row| row.0);
        }
        if label.contains("omni") || (label.contains("traction") && label.contains("anti-static")) {
            return super::super::WheelSize::nominal(surface, inches * INCH_M / 2.).map(|w| w.sku);
        }
        None
    }
}
pub mod prices;
mod stock {
    //! Stock numbers already recognized by the CAD importer and scene finishes.
    //! Kit numbers can cover several lengths or bores. Keep the CAD variant on the occurrence.
    pub(super) const ACCESSORIES: &[(&str, &str, &str)] = &[
        ("217-8004", "VersaHex adapter", "VersaHex Adapter"),
        (
            "276-6101",
            "Shaft collar",
            "Star Drive Clamping Shaft Collar",
        ),
        ("276-6103", "Shaft collar", "Star Drive Shaft Collar"),
        ("228-3510", "Shaft collar", "Rubber Shaft Collar"),
        ("276-3877", "Sprocket", "12T High Strength Sprocket"),
        ("276-3880", "Sprocket", "30T High Strength Sprocket"),
        ("276-2172", "Chain", "High Strength Chain"),
        (
            "276-8034",
            "Shaft adapter",
            "High Strength Shaft Adapter · Round Bore",
        ),
        (
            "276-8235",
            "Shaft adapter",
            "High Strength Shaft Adapter · Square Bore",
        ),
        ("276-3881", "Gear insert", "High Strength Gear Inserts"),
        ("276-1209", "Bearing", "Flat Bearing"),
        ("276-2016", "Bearing", "Pillow Block Bearing"),
        ("276-8383", "Bearing", "High Strength Pillow Block Bearing"),
        ("275-1066", "Spacer", "Nylon Spacer · 1/2\" OD"),
        ("276-6340", "Spacer", "Nylon Spacer · 3/8\" OD"),
        ("276-3441", "Spacer", "High Strength Shaft Spacer"),
        ("275-1024", "Washer", "Steel Washer"),
        ("275-1027", "Nut", "#8-32 Nylock Nut"),
        ("276-2013", "Standoff", "#8-32 Standoff"),
        ("276-6484", "Angle", "Aluminum Angle"),
        ("276-5007", "Screw", "#8-32 × 1/2\" Star Drive Screw"),
        ("276-4993", "Screw", "#8-32 × 5/8\" Star Drive Screw"),
        ("276-4994", "Screw", "#8-32 × 3/4\" Star Drive Screw"),
        ("276-4995", "Screw", "#8-32 × 7/8\" Star Drive Screw"),
        ("276-4996", "Screw", "#8-32 × 1\" Star Drive Screw"),
        ("276-4997", "Screw", "#8-32 × 1-1/4\" Star Drive Screw"),
        ("276-4998", "Screw", "#8-32 × 1-1/2\" Star Drive Screw"),
        ("276-4999", "Screw", "#8-32 × 1-3/4\" Star Drive Screw"),
        ("276-5004", "Screw", "#8-32 × 2\" Star Drive Screw"),
        ("276-8016", "Screw", "#8-32 × 2-1/2\" Star Drive Screw"),
    ];

    pub(super) const STRUCTURE: &[(&str, &str, &str)] = &[
        ("276-1149", "Shaft", "Standard Shaft"),
        ("276-7465", "Shaft", "High Strength Shaft"),
        ("276-2289", "Channel", "Aluminum C-Channel"),
    ];

    // Store pages cover product families. Discontinued or specialized items use
    // the official store search, never a URL supplied by a CAD file.
    pub(super) fn page(kind: &str, sku: &str) -> Option<&'static str> {
        Some(match sku {
            "276-4810" => "276-4810",
            "276-4811" => "276-4811",
            "276-4831" => "276-4831",
            "276-4852" => "276-4852",
            "276-6050" => "276-6050",
            "276-4855" => "276-4855",
            "276-4842" | "276-7040" => "276-4842",
            "276-7465" | "276-8383" | "276-3441" => "hs-hardware",
            "217-6350" | "217-6351" | "217-6352" | "217-6353" | "217-6354" | "217-6355" => {
                "compression-wheels"
            }
            _ if sku.starts_with("217-") => return None,
            _ => match kind {
                "Motor" | "Cartridge" => "276-4840",
                "Wheel" => "wheels",
                "Shaft" => "drive-shafts",
                "Channel" | "Angle" | "Plate" | "Gusset" | "Flat bar" | "Angle bracket" => {
                    "v5-structure"
                }
                "Gear" => "gears",
                "Shaft collar" => "v5-shaft-collars",
                "Chain" | "Sprocket" | "Sprocket insert" => "hs-sprockets-and-chain",
                "Shaft adapter" | "Gear insert" | "Shaft insert" => "hs-hardware",
                "Bearing" => "v5-bearings",
                "Spacer" | "Washer" => "spacers-washers",
                "Screw" | "Bolt" => "all-screws",
                "Nut" => "nuts-8-32",
                "Standoff" => "standoffs-8-32",
                "Rubber band" => "rubber-bands",
                _ => return None,
            },
        })
    }
}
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
mod tests {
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
}
