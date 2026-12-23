use std::{env, fs, path::PathBuf};

#[path = "build/parameters.rs"]
mod parameters;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = "catalog/game.toml";
    println!("cargo:rerun-if-changed={path}");
    let source = fs::read_to_string(path).map_err(|err| format!("{path}: {err}"))?;
    let out = PathBuf::from(env::var("OUT_DIR")?);
    let code = parameters::compile(&source).map_err(|err| format!("{path}: {err}"))?;
    fs::write(out.join("engineering.rs"), code)?;
    Ok(())
}
