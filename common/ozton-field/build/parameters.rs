use std::fmt::Write;

use toml::{Table, Value};

pub fn compile(source: &str) -> Result<String, Box<dyn std::error::Error>> {
    let catalog: Table = source.parse()?;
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

fn valid_name(name: &str) -> bool {
    name.starts_with(|c: char| c.is_ascii_lowercase())
        && name
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
}

fn render(value: &Value) -> Result<(String, String), String> {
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
        _ => return Err(format!("unsupported parameter {value}")),
    })
}
