//! Pack the render meshes verbatim in Z-up coordinates for the host simulator.
use super::*;

pub(super) fn compile(field: &Export, fixtures: &Export, out: &Path) -> Result<(), Error> {
    let mut data = Vec::new();
    let mut code = String::new();
    // Give each perimeter side its own broad-phase bounds while preserving
    // every triangle, including those on the diagonal at each corner.
    let perimeter: Vec<_> = field.group("perimeter").collect();
    for (name, axis, sign) in [
        ("wall_east", 0, 1.),
        ("wall_west", 0, -1.),
        ("wall_south", 2, 1.),
        ("wall_north", 2, -1.),
    ] {
        pack(
            &mut data,
            &mut code,
            name,
            perimeter.iter().copied(),
            |triangle| {
                let [x, _, z] = triangle
                    .into_iter()
                    .fold([0.; 3], |sum, p| std::array::from_fn(|i| sum[i] + p[i]));
                let side = if x.abs() >= z.abs() { 0 } else { 2 };
                side == axis && (if side == 0 { x } else { z }) * sign > 0.
            },
        )?;
    }
    for (export, name) in [
        (field, "tile"),
        (field, "pin"),
        (field, "cup"),
        (fixtures, "goal_alliance"),
        (fixtures, "goal_short"),
        (fixtures, "goal_tall"),
        (fixtures, "loader_body"),
        (fixtures, "loader_rail"),
        (fixtures, "toggle_mount"),
        (fixtures, "toggle_bar"),
    ] {
        pack(&mut data, &mut code, name, export.group(name), |_| true)?;
    }
    fs::write(out.join("collision.bin"), data)?;
    fs::write(out.join("collision.rs"), code)?;
    Ok(())
}

fn pack<'a>(
    data: &mut Vec<u8>,
    code: &mut String,
    name: &str,
    meshes: impl Iterator<Item = &'a Mesh>,
    include: impl Fn([Point; 3]) -> bool,
) -> Result<(), Error> {
    let start = data.len();
    let mut indices = Vec::new();
    let mut vertex_count = 0;
    for mesh in meshes {
        let mut remap = vec![None; mesh.points.len()];
        for &triangle in &mesh.triangles {
            if !include(triangle.map(|i| mesh.points[i])) {
                continue;
            }
            for index in triangle {
                let id = remap[index].get_or_insert_with(|| {
                    let [x, y, z] = mesh.points[index];
                    for coord in [x, -z, y] {
                        data.extend_from_slice(&(coord as f32).to_le_bytes());
                    }
                    let id = vertex_count;
                    vertex_count += 1;
                    id
                });
                let id = u32::try_from(*id)
                    .map_err(|_| format!("collision mesh {name} exceeds u32 indices"))?;
                indices.extend_from_slice(&id.to_le_bytes());
            }
        }
    }
    if indices.is_empty() {
        return Err(format!("missing collision mesh {name}").into());
    }
    let index_start = data.len();
    data.extend(indices);
    writeln!(
        code,
        "pub(crate) static {}: CadMesh = CadMesh::new({start}, {index_start}, {});",
        name.to_ascii_uppercase(),
        data.len()
    )?;
    Ok(())
}
