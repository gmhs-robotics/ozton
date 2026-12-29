use std::fmt::Write;

use toml::{Table, Value};

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Serialize(#[from] toml::ser::Error),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Format(#[from] std::fmt::Error),
    #[error(transparent)]
    Environment(#[from] std::env::VarError),
    #[error(transparent)]
    Toml(#[from] toml::de::Error),
    #[error("{0}")]
    Invalid(String),
}

impl From<String> for Error {
    fn from(message: String) -> Self {
        Self::Invalid(message)
    }
}

impl From<&str> for Error {
    fn from(message: &str) -> Self {
        Self::Invalid(message.into())
    }
}

pub type Files = std::collections::BTreeMap<String, Table>;

/// File names are stable product IDs. Sorting makes generated tables reproducible.
pub fn files(dir: &str) -> Result<Files, Error> {
    let mut files = Files::new();
    for entry in std::fs::read_dir(dir)? {
        let path = entry?.path();
        if path.extension().is_none_or(|ext| ext != "toml") {
            continue;
        }
        let name = path
            .file_stem()
            .and_then(|s| s.to_str())
            .ok_or("invalid file name")?;
        if !valid_name(name) {
            return Err(format!("invalid product ID {name}").into());
        }
        let mut table = std::fs::read_to_string(&path)?
            .parse::<Table>()
            .map_err(|e| format!("{}: {e}", path.display()))?;
        // Provenance and other descriptive data have no runtime representation.
        if table
            .remove("metadata")
            .is_some_and(|value| !value.is_table())
        {
            return Err(format!("{}: expected [metadata] table", path.display()).into());
        }
        files.insert(name.to_owned(), table);
    }
    Ok(files)
}

pub fn compile_table(catalog: Table) -> Result<String, Error> {
    let mut output = String::new();
    for (section, parameters) in catalog {
        if !valid_name(&section) {
            return Err(format!("invalid section {section}").into());
        }
        writeln!(output, "pub mod {section} {{")?;
        let parameters = parameters
            .as_table()
            .ok_or_else(|| format!("expected a table for {section}"))?;
        for (name, value) in parameters {
            if !valid_name(name) {
                return Err(format!("invalid parameter {section}.{name}").into());
            }
            let (ty, literal) = render(value).map_err(|err| format!("{section}.{name}: {err}"))?;
            writeln!(
                output,
                "pub const {}: {ty} = {literal};",
                name.to_ascii_uppercase()
            )?;
        }
        writeln!(output, "}}")?;
    }
    Ok(output)
}

pub fn valid_name(name: &str) -> bool {
    name.starts_with(|c: char| c.is_ascii_lowercase())
        && name
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
}

fn render(value: &Value) -> Result<(String, String), Error> {
    Ok(match value {
        Value::Float(value) if value.is_finite() => ("f64".into(), format!("{value:?}")),
        Value::Integer(value) => ("i64".into(), value.to_string()),
        Value::Boolean(value) => ("bool".into(), value.to_string()),
        Value::String(value) => ("&str".into(), format!("{value:?}")),
        Value::Array(values) => {
            let values = values.iter().map(render).collect::<Result<Vec<_>, _>>()?;
            let (ty, _) = values.first().ok_or("empty parameter array")?;
            let items: Vec<_> = values.iter().map(|(_, value)| value.as_str()).collect();
            if values.iter().all(|(other, _)| other == ty) {
                (
                    format!("[{ty}; {}]", items.len()),
                    format!("[{}]", items.join(", ")),
                )
            } else {
                let types: Vec<_> = values.iter().map(|(ty, _)| ty.as_str()).collect();
                (
                    format!("({})", types.join(", ")),
                    format!("({})", items.join(", ")),
                )
            }
        }
        _ => return Err(format!("unsupported parameter {value}").into()),
    })
}
