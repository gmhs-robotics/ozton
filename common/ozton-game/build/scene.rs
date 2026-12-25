use std::{collections::BTreeMap, fs, path::Path};
pub fn compile(out: &Path) -> Result<(), Box<dyn std::error::Error>> {
    let read = |path: &str| -> Result<toml::Table, Box<dyn std::error::Error>> {
        println!("cargo:rerun-if-changed={path}");
        Ok(fs::read_to_string(path)?.parse()?)
    };
    let finishes = read("../../assets/materials/catalog.toml")?;
    let mut layout = read("../../assets/fields/override/layout.toml")?;
    let tags: BTreeMap<String, usize> = layout.remove("tags").ok_or("missing tags")?.try_into()?;
    let bindings: BTreeMap<String, String> = layout
        .remove("bindings")
        .ok_or("missing bindings")?
        .try_into()?;
    if !layout.is_empty() {
        return Err("unknown field layout key".into());
    }
    let palette = ["yellow", "blue", "red", "grey", "clear"];
    for id in bindings.values().map(String::as_str).chain(palette) {
        if !finishes.contains_key(id) {
            return Err(format!("unknown field finish {id}").into());
        }
    }
    let tags: Vec<_> = tags.iter().collect();
    let bindings: Vec<_> = bindings.iter().collect();
    fs::write(
        out.join("layout.rs"),
        format!(
            "pub(super) static LAYOUT: Layout = Layout::new({palette:?}, &{tags:?}, &{bindings:?});"
        ),
    )?;
    Ok(())
}
