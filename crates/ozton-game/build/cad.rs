//! Measure the baked meshes at build time. Nothing here runs on the Brain.
use std::{fmt::Write, fs, path::Path};

use toml::{Table, Value};

use crate::{
    mesh::{Export, MICRON, Mesh, Point},
    parameters::{Error, Files},
};

#[path = "collision.rs"]
mod collision;
#[path = "fixtures.rs"]
mod fixtures;
#[path = "mount.rs"]
mod mount;
#[path = "piece_geometry.rs"]
mod piece_geometry;

pub fn measure(game: &mut Table, parts: &mut Files, out: &Path) -> Result<(), Error> {
    let field = Export::open("field.glb")?;
    let fixtures = Export::open("override.glb")?;
    if std::env::var_os("CARGO_FEATURE_SIMULATION").is_some() {
        collision::compile(&field, &fixtures, out)?;
    }
    let rail = field.get("perimeter_perimeter")?;
    let [span, outer] = rail.range(|[x, _, z]| x.abs().max(z.abs()));
    let height = rail.range(|p| p[1])[1].max(field.get("perimeter_graphite")?.range(|p| p[1])[1]);
    let dimensions = constants(&[
        ("HALF_SPAN_M", span),
        ("WALL_HEIGHT_M", height),
        ("WALL_THICKNESS_M", outer - span),
    ])?;
    fs::write(out.join("portable.rs"), dimensions)?;
    fs::write(
        out.join("piece_geometry.rs"),
        piece_geometry::measure(&field)?,
    )?;
    // The interlocking tile's diagonal support reaches the grid corner,
    // whereas the axis-aligned bounds include the protruding tabs.
    let pitch = field.get("tile")?.range(|[x, _, z]| x.abs() + z.abs())[1];
    put(section(game, "render_geometry")?, &[("tile_pitch", pitch)])?;
    let tape = fixtures.get("tape_tape")?;
    let zone = |name| -> Result<_, Error> {
        let mesh = fixtures.get(name)?;
        Ok([mesh.range(|p| p[0].abs())[0], mesh.range(|p| p[2].abs())[0]])
    };
    let [x, y] = zone("tape_tapeRed")?;
    let [bx, by] = zone("tape_tapeBlue")?;
    if (x - bx).abs() > MICRON || (y - by).abs() > MICRON {
        return Err("loading-zone tape is no longer symmetric".into());
    }
    put(
        section(game, "field")?,
        &[
            (
                "midfield_tape_edge_m",
                tape.range(|[x, _, z]| x.abs() + z.abs())[0],
            ),
            ("load_zone_inner_x_m", x),
            ("load_zone_inner_y_m", y),
        ],
    )?;

    fixtures::goals(&fixtures, part(parts, "goal")?)?;
    fixtures::toggle(&fixtures, part(parts, "toggle")?)?;
    fixtures::loader(&fixtures, part(parts, "loader")?, span)
}

fn radial_range(points: impl Iterator<Item = Point>) -> Result<[f64; 2], Error> {
    let [min, max] = points
        .map(|[x, _, z]| x.hypot(z))
        .fold([f64::INFINITY, 0_f64], |[lo, hi], r| [lo.min(r), hi.max(r)]);
    if min >= max {
        return Err("missing or degenerate radial section in field CAD".into());
    }
    Ok([min, max])
}

fn part<'a>(parts: &'a mut Files, name: &str) -> Result<&'a mut Table, Error> {
    parts
        .get_mut(name)
        .ok_or_else(|| format!("missing override/{name}.toml").into())
}

fn section<'a>(game: &'a mut Table, key: &str) -> Result<&'a mut Table, Error> {
    game.get_mut(key)
        .and_then(Value::as_table_mut)
        .ok_or_else(|| format!("missing game section {key}").into())
}

fn nodes<'a, const N: usize>(export: &'a Export, data: &mut Table) -> Result<[&'a Mesh; N], Error> {
    let names: Vec<String> = data
        .remove("cad")
        .ok_or("missing cad node list")?
        .try_into()?;
    let meshes = names
        .iter()
        .map(|name| export.get(name))
        .collect::<Result<Vec<_>, _>>()?;
    meshes
        .try_into()
        .map_err(|_| "invalid CAD node count".into())
}

/// Round at emission to suppress float32 noise. Inputs use metres or degrees.
fn dimension(key: &str, input: f64) -> Result<f64, Error> {
    let scaled = (input * 1_000_000.).round();
    if !scaled.is_finite() || scaled <= 0. {
        return Err(format!("invalid CAD dimension {key} = {input}").into());
    }
    Ok(scaled
        / if key.ends_with("_mm") {
            1000.
        } else {
            1_000_000.
        })
}

fn constants(values: &[(&str, f64)]) -> Result<String, Error> {
    let mut code = String::new();
    for &(name, input) in values {
        let value = dimension(name, input)?;
        writeln!(code, "pub const {name}: f64 = {value:?};")?;
    }
    Ok(code)
}

fn put(data: &mut Table, values: &[(&str, f64)]) -> Result<(), Error> {
    for &(key, input) in values {
        let value = dimension(key, input)?;
        if data.insert(key.into(), Value::Float(value)).is_some() {
            return Err(format!("{key} is computed from CAD and cannot be set in TOML").into());
        }
    }
    Ok(())
}
