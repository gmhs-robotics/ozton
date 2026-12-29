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
