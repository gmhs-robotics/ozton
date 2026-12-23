use std::{env, fmt::Write, fs, path::PathBuf};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut output = String::new();
    for path in ["src/range/distance/hardware.toml", "src/inertial/imu.toml"] {
        println!("cargo:rerun-if-changed={path}");
        let input = fs::read_to_string(path).map_err(|err| format!("{path}: {err}"))?;
        let table: toml::Table = input.parse().map_err(|err| format!("{path}: {err}"))?;
        for (section, entries) in table {
            writeln!(output, "pub(crate) mod {section} {{")?;
            let entries = entries
                .as_table()
                .ok_or_else(|| format!("{path}: expected a table for {section}"))?;
            for (key, value) in entries {
                let (ty, literal) = match value {
                    toml::Value::Float(value) if value.is_finite() => ("f64", format!("{value:?}")),
                    toml::Value::Integer(value) if *value >= 0 => ("u64", value.to_string()),
                    _ => return Err(format!("{path}: invalid value for {section}.{key}").into()),
                };
                writeln!(
                    output,
                    "pub(crate) const {}: {ty} = {literal};",
                    key.to_ascii_uppercase()
                )?;
            }
            writeln!(output, "}}")?;
        }
    }
    let out = PathBuf::from(env::var("OUT_DIR")?);
    fs::write(out.join("sensors.rs"), output)?;
    Ok(())
}
