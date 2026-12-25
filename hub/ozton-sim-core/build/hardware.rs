//! Shared hardware properties. Each family validates its additional fields separately.
use std::{collections::BTreeSet, fmt::Write};

use serde::Deserialize;
use toml::{Table, Value};

use crate::components::{Error, identifier};

#[derive(Default)]
pub struct Index {
    skus: BTreeSet<String>,
    rows: String,
}

#[derive(Deserialize)]
struct Common {
    #[serde(default)]
    skus: Vec<String>,
    #[serde(default)]
    aliases: Vec<String>,
    mass_kg: Option<f64>,
    material: Option<String>,
    surface: Option<String>,
}

fn reference(id: Option<String>, ty: &str) -> Result<String, Error> {
    match id {
        None => Ok("None".into()),
        Some(id) if identifier(&id) => {
            Ok(format!("Some(crate::{ty}::{})", id.to_ascii_uppercase()))
        }
        Some(id) => Err(format!("invalid {ty} reference {id:?}").into()),
    }
}

impl Index {
    pub fn add(&mut self, family: &str, id: &str, spec: &mut Table) -> Result<(), Error> {
        // A whole number in a dimensional field has the same Rust type as a decimal.
        for key in [
            "mass_kg",
            "diameter_in",
            "current_a",
            "rated_current_a",
            "nominal_voltage_v",
            "max_power_w",
            "free_rpm",
            "knee_rpm",
            "knee_nm",
            "stall_nm",
            "max_rpm",
            "stall_torque_nm",
            "ticks_per_rev",
        ] {
            if let Some(value) = spec.get_mut(key) {
                let v = value
                    .as_float()
                    .or_else(|| value.as_integer().map(|i| i as f64))
                    .ok_or_else(|| format!("invalid {key}"))?;
                if !v.is_finite() || v <= 0. {
                    return Err(format!("expected positive {key}").into());
                }
                *value = Value::Float(v);
            }
        }
        let Common {
            skus,
            aliases,
            mass_kg,
            material,
            surface,
        } = spec.clone().try_into()?;
        for sku in &skus {
            if sku.trim().is_empty() || sku.trim() != sku || !self.skus.insert(sku.clone()) {
                return Err(format!("empty, untrimmed or duplicate SKU {sku:?}").into());
            }
        }
        if aliases
            .iter()
            .any(|a| a.trim().is_empty() || *a != a.to_ascii_lowercase())
        {
            return Err("expected nonempty lowercase aliases".into());
        }
        let material = reference(material, "MaterialKind")?;
        let surface = reference(surface, "ContactMaterial")?;
        writeln!(
            self.rows,
            "HardwarePart {{ family: {family:?}, id: {id:?}, skus: &{skus:?}, aliases: &{aliases:?}, mass_kg: {mass_kg:?}, material: {material}, surface: {surface} }},"
        )?;
        // Product tables consume only the common fields needed by their physics model.
        if matches!(family, "gear" | "flex" | "wheel" | "bands") {
            spec.remove("surface");
            spec.remove("aliases");
            if family != "gear" {
                spec.remove("material");
            }
            if family != "wheel" {
                spec.remove("mass_kg");
            }
        }
        Ok(())
    }

    pub fn render(self) -> String {
        format!("pub const PARTS: &[HardwarePart] = &[{}];", self.rows)
    }
}
