//! Common properties of the stock parts compiled into this build.
use crate::{ContactMaterial, MaterialKind};

/// Explicit catalog values. Absent measurements and family defaults stay distinct.
#[derive(Debug)]
pub struct HardwarePart {
    pub family: &'static str,
    pub id: &'static str,
    pub skus: &'static [&'static str],
    pub aliases: &'static [&'static str],
    pub mass_kg: Option<f64>,
    pub material: Option<MaterialKind>,
    pub surface: Option<ContactMaterial>,
}

include!(concat!(env!("OUT_DIR"), "/hardware.rs"));

pub fn by_sku(sku: &str) -> Option<&'static HardwarePart> {
    PARTS.iter().find(|part| part.skus.contains(&sku))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_stock_number_resolves_to_its_part() {
        for part in PARTS {
            for sku in part.skus {
                let found = by_sku(sku).unwrap();
                assert_eq!((found.family, found.id), (part.family, part.id));
            }
        }
    }
}
