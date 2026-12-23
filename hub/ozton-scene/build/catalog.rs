use std::{collections::BTreeMap, fmt::Write, fs, path::Path};

use serde::{Deserialize, de::DeserializeOwned};

use crate::texture::Surface;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Finish {
    rgb: u32,
    rough: f32,
    #[serde(default)]
    metal: f32,
    #[serde(default = "opaque")]
    alpha: f32,
    #[serde(default)]
    surface: Surface,
    #[serde(default)]
    unlit: bool,
    #[serde(default)]
    transmission: f32,
    #[serde(default = "dielectric")]
    ior: f32,
}

fn opaque() -> f32 {
    1.
}

fn dielectric() -> f32 {
    1.5
}

type Rules = BTreeMap<String, Vec<String>>;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Ruleset {
    sku: Rules,
    alias: Rules,
    assembly: Rules,
    swatches: BTreeMap<String, Vec<u32>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Layout {
    pins: [[String; 2]; 5],
    cups: [[String; 2]; 2],
    tags: BTreeMap<String, usize>,
    bindings: BTreeMap<String, String>,
}

fn read<T: DeserializeOwned>(path: &str) -> T {
    println!("cargo:rerun-if-changed={path}");
    let source = fs::read_to_string(path).unwrap_or_else(|err| panic!("{path}: {err}"));
    toml::from_str(&source).unwrap_or_else(|err| panic!("{path}: {err}"))
}

pub fn compile(out: &Path) {
    let finishes: BTreeMap<String, Finish> = read("../../assets/materials/catalog.toml");
    let rules: Ruleset = read("../../assets/parts/vex.toml");
    let layout: Layout = read("../../assets/fields/override/layout.toml");
    let mut generated = String::from("static LIBRARY: Library = Library { finishes: &[\n");
    for (name, f) in &finishes {
        assert!(
            f.rgb <= 0xffffff && (1.0..=3.0).contains(&f.ior),
            "invalid finish {name}"
        );
        assert!(
            [f.rough, f.metal, f.alpha, f.transmission]
                .iter()
                .all(|v| (0.0..=1.0).contains(v)),
            "invalid finish {name}"
        );
        writeln!(generated,
            "({name:?}, Finish {{ rgb: {}, rough: {:?}, metal: {:?}, alpha: {:?}, surface: Surface::{:?}, unlit: {}, transmission: {:?}, ior: {:?} }}),",
            f.rgb, f.rough, f.metal, f.alpha, f.surface, f.unlit, f.transmission, f.ior,
        ).unwrap();
    }
    writeln!(generated, "], rules: Ruleset {{").unwrap();
    for (name, map) in [
        ("sku", rules.sku),
        ("alias", rules.alias),
        ("assembly", rules.assembly),
    ] {
        writeln!(generated, "{name}: &[").unwrap();
        for (key, ids) in map {
            for id in &ids {
                assert!(finishes.contains_key(id), "unknown finish {id}");
                assert!(
                    ids.len() <= 1 || rules.swatches.contains_key(id),
                    "missing swatch for {id}"
                );
            }
            writeln!(generated, "({key:?}, &{ids:?}),").unwrap();
        }
        writeln!(generated, "],").unwrap();
    }
    writeln!(generated, "swatches: &[").unwrap();
    for (id, values) in rules.swatches {
        writeln!(generated, "({id:?}, &{values:?}),").unwrap();
    }
    writeln!(generated, "], }} }};").unwrap();
    fs::write(out.join("finishes.rs"), generated).expect("write finishes");

    for id in layout
        .bindings
        .values()
        .chain(layout.pins.iter().chain(&layout.cups).flatten())
    {
        assert!(finishes.contains_key(id), "unknown field finish {id}");
    }
    let tags: Vec<_> = layout.tags.iter().collect();
    let bindings: Vec<_> = layout.bindings.iter().collect();
    let generated = format!(
        "const LAYOUT: Layout = Layout {{ pins: {:?}, cups: {:?}, tags: &{tags:?}, bindings: &{bindings:?} }};",
        layout.pins, layout.cups,
    );
    fs::write(out.join("layout.rs"), generated).expect("write field layout");
}
