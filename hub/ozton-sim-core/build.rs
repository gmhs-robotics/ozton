use std::{env, fs, path::PathBuf};

#[path = "build/bands.rs"]
mod bands;
#[path = "build/components.rs"]
mod components;
#[path = "build/hardware.rs"]
mod hardware;
#[path = "build/materials.rs"]
mod materials;
#[path = "../../common/ozton-field/build/parameters.rs"]
mod parameters;
#[path = "build/products.rs"]
mod products;

fn read_catalog(path: &str) -> Result<String, String> {
    println!("cargo:rerun-if-changed={path}");
    fs::read_to_string(path).map_err(|err| format!("{path}: {err}"))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let out = PathBuf::from(env::var("OUT_DIR")?);
    println!("cargo:rerun-if-changed=catalog");
    let materials = read_catalog("catalog/contacts.toml")?;
    fs::write(out.join("materials.rs"), materials::compile(&materials)?)?;
    components::compile(&out)?;
    let paths = [
        "../../robot/ozton-tracking/src/range/distance/hardware.toml",
        "../../robot/ozton-tracking/src/inertial/imu.toml",
    ];
    let mut generated = String::new();
    for path in paths {
        let code = parameters::compile_table(read_catalog(path)?.parse()?)
            .map_err(|err| format!("{path}: {err}"))?;
        generated.push_str(&code);
    }
    fs::write(out.join("sensor_parameters.rs"), generated)?;
    Ok(())
}
