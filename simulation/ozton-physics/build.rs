use std::{env, fs, path::PathBuf};
#[path = "build/materials.rs"]
mod materials;
#[path = "../../common/parameters.rs"]
mod parameters;

fn main() -> Result<(), parameters::Error> {
    let out = PathBuf::from(env::var("OUT_DIR")?);
    println!("cargo:rerun-if-changed=catalog");
    let materials = fs::read_to_string("catalog/contacts.toml")?;
    fs::write(out.join("materials.rs"), materials::compile(&materials)?)?;
    let imu = "../../robot/ozton-tracking/src/inertial/imu.toml";
    println!("cargo:rerun-if-changed={imu}");
    fs::write(
        out.join("imu.rs"),
        parameters::compile_table(fs::read_to_string(imu)?.parse()?)?,
    )?;
    Ok(())
}
