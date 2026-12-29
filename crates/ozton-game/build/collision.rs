//! Pack the static field and loader contact meshes in Z-up coordinates for the host simulator.
use super::*;

pub(super) fn compile(field: &Export, fixtures: &Export, out: &Path) -> Result<(), Error> {
    let mut data = Vec::new();
    let mut code = String::new();
    // Give each perimeter side its own broad-phase bounds while preserving
    // the shared boundary along the diagonal at each corner.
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
            None,
            |triangle| {
                let [x, _, z] = triangle
                    .into_iter()
                    .fold([0.; 3], |sum, p| std::array::from_fn(|i| sum[i] + p[i]));
                let side = if x.abs() >= z.abs() { 0 } else { 2 };
                side == axis && (if side == 0 { x } else { z }) * sign > 0.
            },
        )?;
    }
    // Target the simulator contact tolerance (0.1 mm) in metre-space.
    const LOADER_ERROR_M: f32 = 0.0001;
    for name in ["loader_body", "loader_rail"] {
        pack(
            &mut data,
            &mut code,
            name,
            fixtures.group(name),
            Some(LOADER_ERROR_M),
            |_| true,
        )?;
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
    error_m: Option<f32>,
    include: impl Fn([Point; 3]) -> bool,
) -> Result<(), Error> {
    let start = data.len();
    let mut indices = Vec::new();
    for mesh in meshes {
        // Weld position-identical vertices split for rendering normals. Reduce
        // each CAD part independently, keeping open edges and small components.
        let vertices: Vec<_> = mesh
            .points
            .iter()
            .map(|&[x, y, z]| [x as f32, -z as f32, y as f32])
            .collect();
        let mut faces = Vec::new();
        for &triangle in &mesh.triangles {
            if include(triangle.map(|i| mesh.points[i])) {
                for i in triangle {
                    faces.push(u32::try_from(i).map_err(|_| "mesh index exceeds u32")?);
                }
            }
        }
        if faces.is_empty() {
            continue;
        }
        let (count, remap) = meshopt::generate_vertex_remap(&vertices, Some(&faces));
        let mut vertices = meshopt::remap_vertex_buffer(&vertices, count, &remap);
        let mut faces = meshopt::remap_index_buffer(Some(&faces), count, &remap);
        if let Some(error) = error_m {
            // Preserve open edges and penalize long, thin replacement triangles
            // that can cut across the thin walls of the chute.
            use meshopt::SimplifyOptions as Options;
            faces = meshopt::simplify_decoder(
                &faces,
                &vertices,
                0,
                error,
                Options::ErrorAbsolute | Options::LockBorder | Options::Regularize,
                None,
            );
        }
        if faces.is_empty() {
            return Err(format!("empty collision part in {name}").into());
        }
        let used = meshopt::optimize_vertex_fetch_in_place(&mut faces, &mut vertices);
        let offset = u32::try_from((data.len() - start) / 12)
            .map_err(|_| "collision mesh exceeds u32 indices")?;
        for i in faces {
            indices.extend_from_slice(
                &offset
                    .checked_add(i)
                    .ok_or("collision mesh exceeds u32 indices")?
                    .to_le_bytes(),
            );
        }
        for coord in vertices[..used].iter().flatten() {
            data.extend_from_slice(&coord.to_le_bytes());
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
