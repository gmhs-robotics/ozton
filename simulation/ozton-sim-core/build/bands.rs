use std::{collections::BTreeMap, fmt::Write};

use serde::Deserialize;

use crate::components::{Error, files};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Band {
    #[serde(skip)]
    id: String,
    #[serde(skip)]
    key: String,
    order: Option<u16>,
    brand: String,
    label: String,
    short_label: String,
    #[serde(default)]
    skus: Vec<String>,
    compound: String,
    flat_length_in: f64,
    width_in: f64,
    thickness_in: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Compound {
    name: String,
    c1_mpa: f64,
    c2_mpa: f64,
    gent_jm: f64,
    max_working_stretch: f64,
}

pub fn compile(catalog: BTreeMap<String, toml::Table>) -> Result<String, Error> {
    let compounds = files("catalog/hardware/compound")?
        .into_iter()
        .map(|(id, table)| Ok((id, table.try_into::<Compound>()?)))
        .collect::<Result<BTreeMap<_, _>, Error>>()?;
    let mut bands = Vec::new();
    for (name, table) in catalog {
        let mut band: Band = table.try_into().map_err(|e| format!("band {name}: {e}"))?;
        // Existing projects persist the snake_case file stem as the model ID.
        for word in name.split('_') {
            let mut chars = word.chars();
            let first = chars.next().ok_or("empty band name segment")?;
            band.id.push(first.to_ascii_uppercase());
            band.id.push_str(chars.as_str());
        }
        band.key = name.clone();
        band.brand = match band.brand.as_str() {
            "vex" => "Vex".into(),
            "office_depot" => "OfficeDepot".into(),
            _ => return Err(format!("unknown brand for {name}").into()),
        };
        if band.skus.len() > 1 {
            return Err(format!("expected one SKU for {name}").into());
        }
        bands.push(band);
    }
    // Retain existing enum indices and menu order. Append new models by default.
    bands.sort_by_key(|b| b.order.unwrap_or(u16::MAX));
    let mut code = String::from(
        r#"#[derive(Clone,Copy,Debug,PartialEq,Eq,Hash,Serialize,Deserialize)]
        pub enum RubberBandModel {"#,
    );
    for b in &bands {
        writeln!(code, "#[serde(rename = {:?})] {},", b.key, b.id)?;
    }
    code.push_str("} impl RubberBandModel {");
    for (name, brand) in [
        ("ALL", ""),
        ("VEX_MODELS", "Vex"),
        ("OFFICE_DEPOT_MODELS", "OfficeDepot"),
    ] {
        let items: Vec<_> = bands
            .iter()
            .filter(|b| brand.is_empty() || b.brand == brand)
            .map(|b| format!("Self::{}", b.id))
            .collect();
        writeln!(
            code,
            "pub const {name}: [Self; {}] = [{}];",
            items.len(),
            items.join(",")
        )?;
    }
    code.push_str("pub const fn entry(self) -> RubberBandCatalogEntry { match self {");
    for b in bands {
        let c = compounds
            .get(&b.compound)
            .ok_or_else(|| format!("unknown compound {}", b.compound))?;
        if ![
            b.flat_length_in,
            b.width_in,
            b.thickness_in,
            c.c1_mpa,
            c.c2_mpa,
            c.gent_jm,
            c.max_working_stretch - 1.,
        ]
        .into_iter()
        .all(|v| v.is_finite() && v > 0.)
        {
            return Err(format!("invalid band dimensions or compound for {}", b.id).into());
        }
        writeln!(
            code,
            "Self::{} => RubberBandCatalogEntry {{
            model: self, brand: RubberBandBrand::{}, label: {:?}, short_label: {:?},
            sku: {:?}, material: {:?}, flat_length_m: {:?} * INCH_M,
            width_m: {:?} * INCH_M, thickness_m: {:?} * INCH_M,
            c1_mpa: {:?}, c2_mpa: {:?}, gent_jm: {:?}, max_working_stretch: {:?},
        }},",
            b.id,
            b.brand,
            b.label,
            b.short_label,
            b.skus.first(),
            c.name,
            b.flat_length_in,
            b.width_in,
            b.thickness_in,
            c.c1_mpa,
            c.c2_mpa,
            c.gent_jm,
            c.max_working_stretch
        )?;
    }
    code.push_str("} } }");
    Ok(code)
}
