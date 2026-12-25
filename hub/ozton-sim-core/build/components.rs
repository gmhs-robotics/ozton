//! Compile loose family-specific settings alongside typed product tables.
use std::{fmt::Write, fs, path::Path};

pub use parameters::{Error, Files, files, valid_name as identifier};
use toml::{Table, Value};

use crate::{bands, parameters, products};

#[derive(Default)]
struct Catalog {
    index: crate::hardware::Index,
    parameters: Table,
    surfaces: String,
    bulk: String,
}

fn assignment(
    table: &mut Table,
    name: &str,
    key: &str,
    ty: &str,
    out: &mut String,
) -> Result<(), Error> {
    if let Some(value) = table.remove(key) {
        let id = value.as_str().ok_or("expected material ID")?;
        if !identifier(name) || !identifier(id) {
            return Err(format!("invalid {name}.{key} = {id}").into());
        }
        writeln!(
            out,
            "pub const {}: crate::{ty} = crate::{ty}::{};",
            name.to_ascii_uppercase(),
            id.to_ascii_uppercase()
        )?;
    }
    Ok(())
}

impl Catalog {
    fn hardware(&mut self, family: &str) -> Result<Files, Error> {
        let mut files = files(&format!("catalog/hardware/{family}"))?;
        for (id, spec) in &mut files {
            self.index
                .add(family, id, spec)
                .map_err(|e| format!("{family}/{id}: {e}"))?;
        }
        Ok(files)
    }

    fn constants(&mut self, name: String, mut data: Table) -> Result<(), Error> {
        assignment(
            &mut data,
            &name,
            "surface",
            "ContactMaterial",
            &mut self.surfaces,
        )?;
        assignment(&mut data, &name, "material", "MaterialKind", &mut self.bulk)?;
        if data.is_empty() {
            return Ok(());
        }
        if self
            .parameters
            .insert(name.clone(), Value::Table(data))
            .is_some()
        {
            return Err(format!("duplicate catalog section {name}").into());
        }
        Ok(())
    }
}

pub fn compile(out: &Path) -> Result<(), Error> {
    let mut catalog = Catalog::default();
    for dir in ["catalog/simulation", "catalog/simulation/tread"] {
        for (name, data) in files(dir)? {
            catalog.constants(name, data)?;
        }
    }
    for family in [
        "device",
        "cartridge",
        "motor",
        "cable",
        "sheet",
        "structure",
    ] {
        for (id, data) in catalog.hardware(family)? {
            let name = match family {
                "motor" => format!("{id}_motor"),
                "device" if matches!(id.as_str(), "imu" | "rotation" | "distance") => {
                    format!("{id}_device")
                }
                _ => id,
            };
            catalog.constants(name, data)?;
        }
    }
    fs::write(
        out.join("bands.rs"),
        bands::compile(catalog.hardware("bands")?)?,
    )?;
    let gears = products::gears(catalog.hardware("gear")?)?;
    let wheels = catalog.hardware("wheel")?;
    let flex = catalog.hardware("flex")?;
    let aliases = products::wheels(wheels, flex, &mut catalog.parameters)?;
    let mut code = parameters::compile_table(catalog.parameters)?;
    writeln!(code, "{aliases}")?;
    writeln!(
        code,
        "pub mod surfaces {{ pub use ozton_field::simulation::surfaces::*; {} }}",
        catalog.surfaces
    )?;
    writeln!(code, "pub mod bulk {{ {} }}", catalog.bulk)?;
    writeln!(code, "pub mod gears {{ {gears} }}")?;
    fs::write(out.join("hardware.rs"), catalog.index.render())?;
    fs::write(out.join("parameters.rs"), code)?;
    Ok(())
}
