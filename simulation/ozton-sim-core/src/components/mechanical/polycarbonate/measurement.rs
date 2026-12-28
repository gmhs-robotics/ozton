//! Estimate the material gauge from opposing skins, independent of the part's pose or bends.
use rapier3d_f64::{
    math::Vector,
    parry::{
        query::{Ray, RayCast},
        shape::Triangle,
    },
};

#[derive(Clone, Copy, Debug)]
pub struct MeshMeasurement {
    pub volume_m3: f64,
    /// Present only when opposing faces support a consistent sheet gauge.
    pub sheet: Option<SheetMeasurement>,
}

#[derive(Clone, Copy, Debug)]
pub struct SheetMeasurement {
    pub thickness_m: f64,
    /// Developed area at the middle of the material, excluding cutouts.
    pub area_m2: f64,
    /// Unit normal of the sampled face that supplied the median gauge.
    pub normal: [f64; 3],
}

struct Face {
    triangle: Triangle,
    normal: Vector,
    cumulative_area: f64,
}

/// Measure a consistently wound, closed triangle mesh in metres. Accepts either winding.
/// Geometry alone cannot determine the material or whether the gauge is competition legal.
pub fn measure_mesh(triangles: impl IntoIterator<Item = [[f64; 3]; 3]>) -> MeshMeasurement {
    let triangles = triangles.into_iter();
    let mut faces = Vec::with_capacity(triangles.size_hint().0);
    let mut origin = None;
    let mut volume6 = 0.0;
    let mut surface = 0.0;
    let mut balance = Vector::ZERO;
    for vertices in triangles {
        let [a, b, c] = vertices.map(Vector::from);
        let triangle = Triangle::new(a, b, c);
        let cross = triangle.scaled_normal();
        let twice_area = cross.length();
        if twice_area == 0.0 {
            continue;
        }
        // A nearby reference point avoids cancellation on meshes far from the origin.
        volume6 += (a - *origin.get_or_insert(a)).dot(cross);
        surface += twice_area / 2.0;
        balance += cross;
        faces.push(Face {
            triangle,
            normal: cross / twice_area,
            cumulative_area: surface,
        });
    }

    let volume_m3 = volume6.abs() / 6.0;
    // On a closed mesh the vector area vanishes. Allow for seams in f32 CAD exports.
    let balanced =
        surface.is_finite() && balance.length() <= 64.0 * f64::from(f32::EPSILON) * surface;
    let sheet = if balanced && volume_m3 > 0.0 && volume_m3.is_finite() {
        measure_gauge(&faces, surface, volume_m3, volume6.signum())
    } else {
        None
    };
    MeshMeasurement { volume_m3, sheet }
}

fn measure_gauge(
    faces: &[Face],
    surface: f64,
    volume: f64,
    winding: f64,
) -> Option<SheetMeasurement> {
    // For two skins S ≈ 2V/t. Permit up to half the surface to be edges and cutout walls.
    // This also bounds the ray length, excluding distances across the part or between folds.
    let max_depth = 4.0 * volume / surface;

    // Stratify by area so tiny fillets and densely tessellated holes cannot dominate.
    // Cap the work at 32 linear scans per source mesh, reusing probes on large faces.
    const SAMPLES: usize = 32;
    let mut depths = Vec::with_capacity(SAMPLES);
    let mut previous = 0;
    for face in faces {
        let end = (face.cumulative_area / surface * SAMPLES as f64).round() as usize;
        if end == previous {
            continue;
        }
        let ray = Ray::new(face.triangle.center(), -winding * face.normal);
        if let Some(depth) = opposing_depth(faces, &ray, winding, max_depth) {
            depths.extend(std::iter::repeat_n((depth, face.normal), end - previous));
        }
        if depths.len() + (SAMPLES - end) <= SAMPLES / 2 {
            return None;
        }
        previous = end;
    }
    depths.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    let (thickness_m, normal) = depths[depths.len() / 2];
    // Require a majority of the entire surface to agree, including failed probes in
    // the denominator. Allow small faceting errors at bends without snapping to a SKU.
    let support = depths
        .iter()
        .filter(|(depth, _)| (depth - thickness_m).abs() <= 0.02 * thickness_m)
        .count();
    (support > SAMPLES / 2).then_some(SheetMeasurement {
        thickness_m,
        area_m2: volume / thickness_m,
        normal: normal.into(),
    })
}

fn opposing_depth(faces: &[Face], ray: &Ray, winding: f64, mut limit: f64) -> Option<f64> {
    let mut alignment = 0.0;
    for face in faces {
        let exit = winding * face.normal.dot(ray.dir);
        if exit <= 0.0 {
            continue;
        }
        // Reject planes beyond this short probe before computing barycentric coordinates.
        let offset = winding * face.normal.dot(face.triangle.a - ray.origin);
        if offset <= 0.0 || offset > limit * exit {
            continue;
        }
        // An oblique wall still occludes a more distant parallel face.
        if let Some(depth) = face.triangle.cast_local_ray(ray, limit, false)
            && depth > 0.0
        {
            limit = depth;
            alignment = exit;
        }
    }
    // Facets on the two sides of a tessellated bend need not line up exactly.
    (alignment >= 5.0_f64.to_radians().cos()).then_some(limit)
}

#[cfg(test)]
mod tests;
