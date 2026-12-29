//! Pack printed tag36h11 decals onto a horizontal CAD face. Work in metres
//! and reserve the one-cell white border around each eight-cell black square.
use glam::{DVec2 as V, DVec3};
use ozton_analysis::project::RobotTag;
const BORDER: f64 = 10. / 8.;
const PLANE: f64 = 0.0001;
type Triangle = [V; 3];

fn clipped_area(triangle: Triangle, center: V, half: f64) -> f64 {
    let mut vertices = triangle.map(|v| v - center).to_vec();
    for normal in [V::X, -V::X, V::Y, -V::Y] {
        let Some(&last) = vertices.last() else {
            return 0.;
        };
        let mut prev = last;
        let mut out = Vec::with_capacity(7);
        for next in vertices {
            let a = prev.dot(normal) - half;
            let b = next.dot(normal) - half;
            if (a > 0.) != (b > 0.) {
                out.push(prev.lerp(next, a / (a - b)));
            }
            if b <= 0. {
                out.push(next);
            }
            prev = next;
        }
        vertices = out;
    }
    vertices
        .iter()
        .zip(vertices.iter().cycle().skip(1))
        .map(|(a, b)| a.perp_dot(*b))
        .sum::<f64>()
        .abs()
        * 0.5
}

fn pack(face: &[Triangle], blocked: &[Triangle], size: f64, existing: &[RobotTag]) -> Vec<V> {
    let side = size * BORDER;
    let (min, max) = face.iter().flatten().fold(
        (V::splat(f64::INFINITY), V::splat(f64::NEG_INFINITY)),
        |(a, b), &p| (a.min(p), b.max(p)),
    );
    let count = ((max - min) / side + V::splat(1e-6)).floor();
    if count.min_element() < 1. || count.max_element() > 1024. {
        return vec![];
    }
    let free = |p: V| {
        if existing.iter().any(|tag| {
            let center = V::new(tag.right_m, tag.forward_m);
            let (s, c) = tag.top_yaw_rad.sin_cos();
            (center - p).abs().max_element()
                < 0.5 * (side + BORDER * tag.size_m * (s.abs() + c.abs())) - 1e-8
        }) {
            return false;
        }
        let area = face
            .iter()
            .map(|&t| clipped_area(t, p, side / 2.))
            .sum::<f64>();
        (area - side * side).abs() < side * side * 1e-5
            && !blocked
                .iter()
                .any(|&t| clipped_area(t, p, side / 2.) > 1e-12)
    };
    // Try centred and edge-aligned grids. Cutouts and occlusions can
    // change which alignment fits more decals.
    let mut best = vec![];
    let slack = max - min - count * side;
    for x in [0.5, 0., 1.] {
        for y in [0.5, 0., 1.] {
            let start = min + slack * V::new(x, y) + V::splat(side / 2.);
            let mut grid = vec![];
            for i in 0..count.x as usize {
                for j in 0..count.y as usize {
                    let p = start + V::new(i as f64, j as f64) * side;
                    if free(p) {
                        grid.push(p);
                    }
                }
            }
            if grid.len() > best.len() {
                best = grid;
            }
        }
    }
    best
}

impl super::RobotModel {
    pub(crate) fn fit_tags(
        &self,
        path: &[String],
        height: f64,
        size: f64,
        tags: &[RobotTag],
    ) -> Result<Vec<RobotTag>, &'static str> {
        if !height.is_finite() || height <= 0. || !(0.01..=0.5).contains(&size) {
            return Err("Pick a horizontal surface and a valid print size.");
        }
        let instance = self
            .assembly
            .instances
            .iter()
            .find(|i| i.path == path)
            .ok_or("Select a fixed CAD part.")?;
        let triangles = |part: &super::glb::Instance| {
            let transform = (self.rebase * part.transform).as_dmat4();
            self.assembly.meshes[part.mesh]
                .as_ref()
                .unwrap()
                .gpu
                .source_triangles()
                .map(move |t| t.map(|p| transform.transform_point3(DVec3::from_array(p))))
        };
        let mut z = None;
        let mut face = Vec::new();
        for tri in triangles(instance) {
            if tri.iter().all(|p| (p.z - height).abs() <= PLANE)
                && (tri[1] - tri[0]).cross(tri[2] - tri[0]).z > 0.
            {
                z = Some(tri[0].z);
                face.push(tri.map(|v| v.truncate()));
            }
        }
        let height_m = z.ok_or("Choose an upward-facing, flat surface on the chassis.")?;
        let mut blocked = Vec::new();
        let min = face.iter().flatten().copied().reduce(V::min).unwrap();
        let max = face.iter().flatten().copied().reduce(V::max).unwrap();
        for part in &self.assembly.instances {
            let mesh = self.assembly.meshes[part.mesh].as_ref().unwrap();
            let t = self.rebase * part.transform;
            let center = t.transform_point3((mesh.min + mesh.max) * 0.5).as_dvec3();
            let radius = f64::from((mesh.max - mesh.min).length()) * 0.5;
            if center.z + radius <= height_m + PLANE
                || center
                    .truncate()
                    .distance(center.truncate().clamp(min, max))
                    > radius
            {
                continue;
            }
            for tri in triangles(part) {
                if tri.iter().any(|v| v.z > height_m + PLANE) {
                    let projected = tri.map(|v| v.truncate());
                    if !projected.iter().all(|v| v.x < min.x)
                        && !projected.iter().all(|v| v.x > max.x)
                        && !projected.iter().all(|v| v.y < min.y)
                        && !projected.iter().all(|v| v.y > max.y)
                    {
                        blocked.push(projected);
                    }
                }
            }
        }
        let mut ids = (200..=255)
            .filter(|id| !tags.iter().any(|t| t.id == *id))
            .peekable();
        if ids.peek().is_none() {
            return Err("All robot tag IDs are in use.");
        }
        let layout = pack(&face, &blocked, size, tags);
        if layout.is_empty() {
            return Err("No clear space for this print size. Pick another face or a smaller tag.");
        }
        Ok(layout
            .into_iter()
            .zip(ids)
            .map(|(p, id)| RobotTag {
                id,
                size_m: size,
                height_m,
                right_m: p.x,
                forward_m: p.y,
                top_yaw_rad: 0.,
            })
            .collect())
    }
}

#[test]
fn layouts_reserve_borders_holes_and_existing_tags() {
    let a = V::ZERO;
    let b = V::new(0.25, 0.);
    let c = V::new(0.25, 0.125);
    let d = V::new(0., 0.125);
    let face = [[a, b, c], [c, d, a]];
    assert_eq!(pack(&face, &[], 0.1, &[]).len(), 2);
    assert_eq!(pack(&face, &[[a, d, V::new(0.05, 0.)]], 0.1, &[]).len(), 1);
    assert!(pack(&face, &[], 0.11, &[]).is_empty());
    let tag = RobotTag {
        id: 200,
        size_m: 0.1,
        height_m: 0.25,
        right_m: 0.0625,
        forward_m: 0.0625,
        top_yaw_rad: 0.,
    };
    assert_eq!(pack(&face, &[], 0.1, &[tag]).len(), 1);
}
