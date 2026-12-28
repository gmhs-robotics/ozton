#[cfg(feature = "vex")]
use std::{env, fmt::Write, fs, path::PathBuf};

#[cfg(feature = "vex")]
#[derive(Debug, thiserror::Error)]
enum BuildError {
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Environment(#[from] std::env::VarError),
    #[error(transparent)]
    Format(#[from] std::fmt::Error),
    #[error("{path}: {source}")]
    Configuration {
        path: &'static str,
        source: toml::de::Error,
    },
    #[error("{path}: {source}")]
    Read {
        path: &'static str,
        source: std::io::Error,
    },
    #[error("{path}: expected a table for {section}")]
    Table { path: &'static str, section: String },
    #[error("{path}: invalid value for {section}.{key}")]
    Value {
        path: &'static str,
        section: String,
        key: String,
    },
}

#[cfg(not(feature = "vex"))]
fn main() {
    println!("cargo:rerun-if-changed=build.rs");
}

#[cfg(feature = "vex")]
fn main() -> Result<(), BuildError> {
    let mut output = String::new();
    for path in ["src/range/distance/hardware.toml", "src/inertial/imu.toml"] {
        println!("cargo:rerun-if-changed={path}");
        let input = fs::read_to_string(path).map_err(|source| BuildError::Read { path, source })?;
        let table: toml::Table = input
            .parse()
            .map_err(|source| BuildError::Configuration { path, source })?;
        for (section, entries) in table {
            writeln!(output, "pub(crate) mod {section} {{")?;
            let entries = entries.as_table().ok_or_else(|| BuildError::Table {
                path,
                section: section.clone(),
            })?;
            for (key, value) in entries {
                let (ty, literal) = match value {
                    toml::Value::Float(value) if value.is_finite() => ("f64", format!("{value:?}")),
                    toml::Value::Integer(value) if *value >= 0 => ("u64", value.to_string()),
                    _ => {
                        return Err(BuildError::Value {
                            path,
                            section,
                            key: key.clone(),
                        });
                    }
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
