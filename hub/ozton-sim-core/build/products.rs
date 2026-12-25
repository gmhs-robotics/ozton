use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Write,
};

use serde::Deserialize;
use toml::{Table, Value};

use crate::components::{Error, Files, identifier};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Gear {
    series: String,
    skus: Vec<String>,
    teeth: u16,
    material: Option<String>,
}

pub fn gears(files: Files) -> Result<String, Error> {
    let mut rows = BTreeMap::<String, BTreeMap<u16, Gear>>::new();
    for (name, file) in files {
        let g: Gear = file.try_into().map_err(|e| format!("gear/{name}: {e}"))?;
        if !matches!(g.series.as_str(), "standard" | "hs" | "hs_v2")
            || g.teeth == 0
            || g.skus.is_empty()
            || g.material.as_ref().is_some_and(|m| !identifier(m))
        {
            return Err(format!("invalid gear {name}").into());
        }
        if rows
            .entry(g.series.clone())
            .or_default()
            .insert(g.teeth, g)
            .is_some()
        {
            return Err(format!("duplicate gear size {name}").into());
        }
    }
    let mut code = String::new();
    for (series, gears) in rows {
        writeln!(
            code,
            "pub const {}: &[(&str,u16,crate::MaterialKind)] = &[",
            series.to_ascii_uppercase()
        )?;
        for (teeth, gear) in gears {
            let material = gear.material.map_or_else(
                || "super::bulk::GEAR".to_owned(),
                |id| format!("crate::MaterialKind::{}", id.to_ascii_uppercase()),
            );
            for sku in gear.skus {
                writeln!(code, "({sku:?},{teeth},{material}),")?;
            }
        }
        writeln!(code, "];")?;
    }
    Ok(code)
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Wheel {
    skus: Vec<String>,
    kind: String,
    diameter_in: f64,
    mass_kg: f64,
    #[serde(default)]
    legacy: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Flex {
    skus: Vec<String>,
    diameter_in: f64,
    shore_a: u8,
}

pub fn wheels(files: Files, flex: Files, parameters: &mut Table) -> Result<String, Error> {
    let mut sizes = Vec::new();
    for (id, file) in files {
        let wheel: Wheel = file.try_into().map_err(|e| format!("wheel/{id}: {e}"))?;
        if !matches!(wheel.kind.as_str(), "omni" | "traction") || wheel.skus.is_empty() {
            return Err(format!("invalid wheel {id}").into());
        }
        sizes.push(wheel);
    }
    // Prefer current products when an old project knows only a diameter.
    sizes.sort_by(|a, b| {
        a.legacy
            .cmp(&b.legacy)
            .then(a.diameter_in.total_cmp(&b.diameter_in))
    });
    let mut aliases = Vec::new();
    for kind in ["omni", "traction"] {
        let mut rows = Vec::new();
        for w in sizes.iter().filter(|w| w.kind == kind) {
            let sku = &w.skus[0];
            for alias in &w.skus[1..] {
                aliases.push([alias, sku]);
            }
            rows.push((sku, w.diameter_in, w.mass_kg));
        }
        parameters["wheel"]
            .as_table_mut()
            .unwrap()
            .insert(format!("{kind}_sizes"), Value::try_from(rows)?);
    }
    let mut rows = Vec::new();
    let mut seen = BTreeSet::new();
    for (id, file) in flex {
        let w: Flex = file.try_into().map_err(|e| format!("flex/{id}: {e}"))?;
        if w.skus.is_empty()
            || !(20..=80).contains(&w.shore_a)
            || !seen.insert((w.diameter_in.to_bits(), w.shore_a))
        {
            return Err(format!("invalid or duplicate Flex wheel {id}").into());
        }
        rows.extend(
            w.skus
                .into_iter()
                .map(|sku| (sku, w.diameter_in, i64::from(w.shore_a))),
        );
    }
    parameters["flex"]
        .as_table_mut()
        .unwrap()
        .insert("sizes".into(), Value::try_from(rows)?);
    Ok(format!(
        "pub const WHEEL_ALIASES: &[[&str; 2]] = &{aliases:?};"
    ))
}
