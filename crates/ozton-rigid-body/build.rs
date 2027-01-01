use std::{collections::BTreeMap, env, fmt::Write, fs, path::PathBuf};

use serde::Deserialize;

#[path = "../parameters.rs"]
mod parameters;

fn main() -> Result<(), parameters::Error> {
    let out = PathBuf::from(env::var("OUT_DIR")?);
    println!("cargo:rerun-if-changed=catalog");
    let materials = fs::read_to_string("catalog/contacts.toml")?;
    fs::write(out.join("materials.rs"), compile_materials(&materials)?)?;
    let imu = "../../robot/ozton-tracking/src/inertial/imu.toml";
    println!("cargo:rerun-if-changed={imu}");
    fs::write(
        out.join("imu.rs"),
        parameters::compile_table(fs::read_to_string(imu)?.parse()?)?,
    )?;
    Ok(())
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Catalog {
    contact: Contact,
    bulk: Bulk,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Contact {
    default: String,
    peak_slip_mps: f64,
    slip_falloff: f64,
    estimated_sliding_fraction: f64,
    #[serde(skip)]
    references: BTreeMap<String, [f64; 2]>,
    pairs: Vec<Pair>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Pair {
    materials: [String; 2],
    mu_s: f64,
    mu_k: Option<f64>,
    source: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Bulk {
    default: String,
    fallback_surface: String,
    #[serde(skip)]
    density_kg_m3: BTreeMap<String, f64>,
    #[serde(skip)]
    contact: BTreeMap<String, String>,
}

fn identities(out: &mut String, ty: &str, ids: &[&String], default: &str) -> std::fmt::Result {
    assert!(ids.len() <= 256 && ids.iter().all(|id| parameters::valid_name(id)));
    assert!(ids.iter().any(|id| id.as_str() == default));
    writeln!(out, "impl {ty} {{")?;
    for (index, id) in ids.iter().enumerate() {
        writeln!(
            out,
            "pub const {}: Self = Self({index});",
            id.to_ascii_uppercase()
        )?;
    }
    writeln!(
        out,
        "const DEFAULT: Self = Self::{};",
        default.to_ascii_uppercase()
    )?;
    writeln!(out, "const IDS: &'static [&'static str] = &{ids:?};")?;
    writeln!(out, "}}")
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Material {
    density_kg_m3: Option<f64>,
    surface: Option<String>,
    mu_s: Option<f64>,
    mu_k: Option<f64>,
}

fn compile_materials(source: &str) -> Result<String, parameters::Error> {
    let Catalog {
        mut contact,
        mut bulk,
    } = toml::from_str(source)?;
    for (id, data) in parameters::files("catalog/materials")? {
        let mat: Material = data.try_into().map_err(|e| format!("material {id}: {e}"))?;
        match (mat.mu_s, mat.mu_k) {
            (Some(mu_s), Some(mu_k)) => {
                contact.references.insert(id.clone(), [mu_s, mu_k]);
            }
            (None, None) if mat.density_kg_m3.is_some() => {}
            _ => return Err(format!("{id}: specify both mu_s and mu_k for a surface").into()),
        }
        if let Some(density) = mat.density_kg_m3 {
            bulk.density_kg_m3.insert(id.clone(), density);
        }
        if let Some(surface) = mat.surface {
            bulk.contact.insert(id, surface);
        }
    }
    let mut out = String::new();
    let mut contact_ids: Vec<_> = contact.references.keys().collect();
    contact_ids.sort_by_key(|id| (id.as_str() != contact.default, id.as_str()));
    let bulk_ids: Vec<_> = bulk.density_kg_m3.keys().collect();
    identities(&mut out, "ContactMaterial", &contact_ids, &contact.default)?;
    identities(&mut out, "MaterialKind", &bulk_ids, &bulk.default)?;

    let friction = |[peak, sliding]: [f64; 2]| {
        assert!(peak.is_finite() && sliding > 0. && sliding <= peak);
        format!("FrictionPair {{ peak: {peak:?}, sliding: {sliding:?} }}")
    };
    let contact_index = |id: &str| {
        contact_ids
            .iter()
            .position(|key| key.as_str() == id)
            .ok_or_else(|| format!("unknown contact material {id}"))
    };
    assert!(contact.peak_slip_mps.is_finite() && contact.peak_slip_mps > 0.);
    assert!(contact.slip_falloff.is_finite() && contact.slip_falloff > 0.);
    assert!((0.0..=1.0).contains(&contact.estimated_sliding_fraction));
    let mut pairs = BTreeMap::new();
    for pair in contact.pairs {
        assert!(!pair.source.is_empty());
        let mut indices = [
            contact_index(&pair.materials[0])?,
            contact_index(&pair.materials[1])?,
        ];
        indices.sort_unstable();
        let sliding = pair
            .mu_k
            .unwrap_or(pair.mu_s * contact.estimated_sliding_fraction);
        assert!(
            pairs
                .insert(indices, friction([pair.mu_s, sliding]))
                .is_none(),
            "duplicate contact pair {:?}",
            pair.materials
        );
    }

    writeln!(
        out,
        "pub const DEFAULT_PEAK_SLIP_MPS: f64 = {:?};",
        contact.peak_slip_mps
    )?;
    writeln!(out, "const SLIP_FALLOFF: f64 = {:?};", contact.slip_falloff)?;
    writeln!(out, "const FRICTION: &[&[FrictionPair]] = &[")?;
    for (a, id_a) in contact_ids.iter().enumerate() {
        writeln!(out, "&[")?;
        for (b, id_b) in contact_ids.iter().enumerate() {
            let indices = [a.min(b), a.max(b)];
            let value = pairs.get(&indices).cloned().unwrap_or_else(|| {
                let [peak_a, slide_a] = contact.references[*id_a];
                let [peak_b, slide_b] = contact.references[*id_b];
                friction([(peak_a * peak_b).sqrt(), (slide_a * slide_b).sqrt()])
            });
            writeln!(out, "{value},")?;
        }
        writeln!(out, "],")?;
    }
    writeln!(out, "];")?;
    for &reference in contact.references.values() {
        friction(reference);
    }

    let densities: Vec<_> = bulk.density_kg_m3.values().copied().collect();
    assert!(densities.iter().all(|&v| v.is_finite() && v > 0.));
    writeln!(out, "const DENSITIES: &[f64] = &{densities:?};")?;
    assert!(
        bulk.contact
            .keys()
            .all(|id| bulk.density_kg_m3.contains_key(id))
    );
    let fallback = contact_index(&bulk.fallback_surface)?;
    let surfaces: Vec<_> = bulk_ids
        .iter()
        .map(|id| {
            bulk.contact
                .get(*id)
                .map_or(Ok(fallback), |surface| contact_index(surface))
        })
        .collect::<Result<_, _>>()?;
    writeln!(out, "const SURFACES: &[u8] = &{surfaces:?};")?;
    Ok(out)
}
