use crate::DescriptionError;

fn valid(name: &str) -> bool {
    let mut bytes = name.bytes();
    bytes
        .next()
        .is_some_and(|b| b.is_ascii_alphabetic() || b == b'_')
        && bytes.all(|b| b.is_ascii_alphanumeric() || b == b'_')
        && !matches!(
            name,
            "_" | "as"
                | "break"
                | "const"
                | "continue"
                | "crate"
                | "else"
                | "enum"
                | "extern"
                | "false"
                | "fn"
                | "for"
                | "if"
                | "impl"
                | "in"
                | "let"
                | "loop"
                | "match"
                | "mod"
                | "move"
                | "mut"
                | "pub"
                | "ref"
                | "return"
                | "self"
                | "Self"
                | "static"
                | "struct"
                | "super"
                | "trait"
                | "true"
                | "type"
                | "unsafe"
                | "use"
                | "where"
                | "while"
                | "async"
                | "await"
                | "dyn"
                | "abstract"
                | "become"
                | "box"
                | "do"
                | "final"
                | "macro"
                | "override"
                | "priv"
                | "typeof"
                | "unsized"
                | "virtual"
                | "yield"
                | "try"
                | "gen"
        )
}

fn reserved(name: &str, grouped: bool) -> bool {
    matches!(
        name,
        "display" | "controller" | "partner_controller" | "footprint" | "tracking_origin" | "ports"
    ) || grouped && matches!(name, "drivetrain" | "peripherals" | "calibration")
}

pub(super) fn check(
    name: &str,
    path: &str,
    root: bool,
    grouped: bool,
) -> Result<(), DescriptionError> {
    if !valid(name) || (root && reserved(name, grouped)) {
        return Err(DescriptionError::Validation(format!(
            "'{path}' must be a valid Rust identifier and not a reserved Hardware field"
        )));
    }
    Ok(())
}

pub(super) fn suggestion(label: &str) -> String {
    let mut name = label
        .split(|ch: char| !ch.is_ascii_alphanumeric())
        .filter(|part| !part.is_empty())
        .collect::<Vec<_>>()
        .join("_")
        .to_ascii_lowercase();
    if name.is_empty() {
        name = "device".into();
    } else if !valid(&name) || reserved(&name, true) {
        name.insert_str(0, "device_");
    }
    name
}

pub(super) fn type_suffix(path: &str) -> String {
    let mut suffix = String::new();
    for word in path.split(['.', '_']).filter(|s| !s.is_empty()) {
        suffix.push(word.as_bytes()[0].to_ascii_uppercase() as char);
        suffix.push_str(&word[1..]);
    }
    suffix
}
