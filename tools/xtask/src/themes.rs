//! Keep the phone's offline palettes in sync with Hub's built-in themes.
use std::{fs, path::Path};

use toml_edit::{DocumentMut, Table};

use crate::error::{Error, Result};

pub fn generate(check: bool) -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let themes = root.join("hub/ozton-hub/themes");
    let ozton = fs::read_to_string(themes.join("ozton.toml"))?.parse::<DocumentMut>()?;
    let cat = fs::read_to_string(themes.join("catppuccin.toml"))?.parse::<DocumentMut>()?;
    let mut swift = String::from(
        "// Generated from hub/ozton-hub/themes by cargo xtask themes.\nimport SwiftUI\n\nextension OztonPalette {\n",
    );
    for (name, table) in [
        ("dark", &ozton["dark"]),
        ("light", &ozton["light"]),
        ("latte", &cat["variants"]["latte"]),
        ("frappe", &cat["variants"]["frappe"]),
        ("macchiato", &cat["variants"]["macchiato"]),
        ("mocha", &cat["variants"]["mocha"]),
    ] {
        let table = table.as_table().ok_or(Error::Missing("missing palette"))?;
        swift.push_str(&format!("    static let {name} = OztonPalette(\n"));
        for role in [
            "bg",
            "panel",
            "raised",
            "border",
            "outline",
            "text",
            "muted",
            "dim",
            "green",
            "danger",
            "on_action",
            "accent",
        ] {
            let label = if role == "on_action" {
                "onAction"
            } else {
                role
            };
            let comma = if role == "accent" { "" } else { "," };
            swift.push_str(&format!(
                "        {label}: {}{comma}\n",
                color(table, role)?
            ));
        }
        swift.push_str("    )\n\n");
    }
    swift.push_str("    static func tint(_ accent: OztonAccent, light: Bool) -> Color {\n        switch accent {\n");
    let accents = &ozton["accents"];
    for (key, name) in [
        ("override", "gold"),
        ("cyan", "classicCyan"),
        ("pushback", "pushBackOrange"),
        ("highstakes", "highStakesLime"),
    ] {
        let tint = |mode: &str| color(accent_table(&accents[mode])?, key);
        swift.push_str(&format!(
            "        case .{name}: light ? {} : {}\n",
            tint("light")?,
            tint("dark")?
        ));
    }
    swift.push_str("        }\n    }\n}\n");
    let file = root.join("ios/OztonHub/Theme/Palettes.generated.swift");
    if check {
        if fs::read_to_string(file)?.replace("\r\n", "\n") != swift {
            return Err(Error::Check(
                "Stale iOS palettes. Run cargo xtask themes".into(),
            ));
        }
    } else {
        fs::write(file, swift)?;
    }
    Ok(())
}

fn accent_table(item: &toml_edit::Item) -> Result<&Table> {
    item.as_table()
        .ok_or(Error::Missing("missing theme accents"))
}

fn color(table: &Table, key: &str) -> Result<String> {
    let hex = table
        .get(key)
        .and_then(|v| v.as_str())
        .and_then(|s| s.strip_prefix('#'))
        .filter(|s| s.len() == 6 && s.bytes().all(|b| b.is_ascii_hexdigit()))
        .ok_or_else(|| Error::Check(format!("Expected #RRGGBB for {key}")))?;
    Ok(format!("Color(hex: 0x{hex})"))
}
