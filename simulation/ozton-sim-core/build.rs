use std::{env, fs, path::PathBuf};

#[path = "build/bands.rs"]
mod bands;
#[path = "build/components.rs"]
mod components;
#[path = "build/hardware.rs"]
mod hardware;
#[path = "../../common/parameters.rs"]
mod parameters;
#[path = "build/products.rs"]
mod products;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let out = PathBuf::from(env::var("OUT_DIR")?);
    println!("cargo:rerun-if-changed=catalog");
    components::compile(&out)?;
    let path = "../../robot/ozton-tracking/src/range/distance/hardware.toml";
    println!("cargo:rerun-if-changed={path}");
    let data = fs::read_to_string(path).map_err(|err| format!("{path}: {err}"))?;
    let generated =
        parameters::compile_table(data.parse()?).map_err(|err| format!("{path}: {err}"))?;
    fs::write(out.join("sensor_parameters.rs"), generated)?;
    Ok(())
}
