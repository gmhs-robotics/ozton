use std::{env, fs, path::PathBuf};

#[path = "build/materials.rs"]
mod materials;
#[path = "../../common/ozton-field/build/parameters.rs"]
mod parameters;

fn read_catalog(path: &str) -> Result<String, String> {
    println!("cargo:rerun-if-changed={path}");
    fs::read_to_string(path).map_err(|err| format!("{path}: {err}"))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let out = PathBuf::from(env::var("OUT_DIR")?);
    let materials = read_catalog("catalog/materials.toml")?;
    fs::write(out.join("materials.rs"), materials::compile(&materials))?;
    let path = "catalog/parameters.toml";
    let parameters =
        parameters::compile(&read_catalog(path)?).map_err(|err| format!("{path}: {err}"))?;
    fs::write(out.join("parameters.rs"), parameters)?;
    let paths = [
        "../../robot/ozton-tracking/src/range/distance/hardware.toml",
        "../../robot/ozton-tracking/src/inertial/imu.toml",
    ];
    let mut generated = String::new();
    for path in paths {
        let code =
            parameters::compile(&read_catalog(path)?).map_err(|err| format!("{path}: {err}"))?;
        generated.push_str(&code);
    }
    fs::write(out.join("sensor_parameters.rs"), generated)?;
    Ok(())
}
