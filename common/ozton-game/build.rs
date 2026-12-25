use std::{env, fs, path::PathBuf};

#[path = "build/cad.rs"]
mod cad;
#[path = "build/mesh.rs"]
mod mesh;
#[path = "../parameters.rs"]
mod parameters;
#[path = "build/scene.rs"]
mod scene;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    println!("cargo:rerun-if-changed=catalog");
    let mut game: toml::Table = fs::read_to_string("catalog/game.toml")?.parse()?;
    let mut parts = parameters::files("catalog/override")?;
    game.entry("override_field")
        .or_insert_with(|| toml::Value::Table(toml::Table::new()));
    let out = PathBuf::from(env::var("OUT_DIR")?);
    if env::var_os("CARGO_FEATURE_SCENE").is_some() {
        scene::compile(&out)?;
    }
    cad::measure(&mut game, &mut parts, &out)?;
    // Only the original parts need legacy prefixes. New files get their own module.
    for (part, table) in parts {
        if !matches!(part.as_str(), "goal" | "piece" | "cup" | "pin") {
            if game
                .insert(part.clone(), toml::Value::Table(table))
                .is_some()
            {
                return Err(format!("duplicate game section {part}").into());
            }
            continue;
        }
        for (key, value) in table {
            let section = match (part.as_str(), key.as_str()) {
                ("goal", "opening_radius_m" | "base_thickness_m") => "field",
                ("goal", _) => "override_field",
                _ => "field",
            };
            let name = format!("{part}_{key}");
            let values = game
                .get_mut(section)
                .and_then(toml::Value::as_table_mut)
                .ok_or_else(|| format!("missing game section {section}"))?;
            if values.insert(name.clone(), value).is_some() {
                return Err(format!("duplicate {section}.{name} in {part}.toml").into());
            }
        }
    }
    let mut surfaces = String::new();
    for (name, data) in parameters::files("catalog/surfaces")? {
        use std::fmt::Write;
        let id = data
            .get("surface")
            .and_then(toml::Value::as_str)
            .filter(|id| parameters::valid_name(id))
            .ok_or_else(|| format!("invalid surface in {name}.toml"))?;
        writeln!(
            surfaces,
            "pub const {}: ContactMaterial = ContactMaterial::{};",
            name.to_ascii_uppercase(),
            id.to_ascii_uppercase()
        )?;
    }
    fs::write(out.join("surfaces.rs"), surfaces)?;
    let code = parameters::compile_table(game)?;
    fs::write(out.join("engineering.rs"), code)?;
    Ok(())
}
