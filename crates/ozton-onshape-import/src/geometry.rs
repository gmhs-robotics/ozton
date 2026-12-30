//! Binary glTF (GLB) triangle meshes decoded directly from Onshape exports.
mod gltf;

pub(crate) use gltf::decode_gltf;
pub use gltf::{onshape_occurrence, resolve_node_occurrence};
use ozton_robot_model::ColliderShape;

use crate::{ImportError, math::*};

#[derive(Debug, Clone)]
pub struct TriangleMesh {
    pub name: String,
    pub occurrence: Vec<String>,
    pub vertices: Vec<V>,
    pub triangles: Vec<[u32; 3]>,
    pub transform: Matrix,
}

#[derive(Clone, Copy, Debug)]
pub struct Bounds {
    pub min: V,
    pub max: V,
}

impl Bounds {
    pub fn from_points(mut points: impl Iterator<Item = V>) -> Option<Self> {
        let first = points.next()?;
        let mut bounds = Self {
            min: first,
            max: first,
        };
        for p in points {
            for (i, x) in p.into_iter().enumerate() {
                bounds.min[i] = bounds.min[i].min(x);
                bounds.max[i] = bounds.max[i].max(x);
            }
        }
        Some(bounds)
    }

    pub fn center(self) -> V {
        scale(add(self.min, self.max), 0.5)
    }

    pub fn size(self) -> V {
        sub(self.max, self.min)
    }

    pub(crate) fn corners(self) -> impl Iterator<Item = V> {
        (0..8).map(move |mask| {
            std::array::from_fn(|i| {
                if mask & (1 << i) == 0 {
                    self.min[i]
                } else {
                    self.max[i]
                }
            })
        })
    }
}

pub(super) fn invalid(s: &str) -> ImportError {
    ImportError::Invalid(format!("mesh: {s}"))
}

impl TriangleMesh {
    pub fn aabb(&self) -> Option<Bounds> {
        Bounds::from_points(self.vertices.iter().copied())
    }

    pub fn obb(&self) -> Option<(Matrix, V)> {
        let mut best = self.aabb()?;
        let mut axes = ID;
        let volume = |b: Bounds| b.size().into_iter().product::<f64>();
        for tri in self
            .triangles
            .iter()
            .step_by(self.triangles.len().div_ceil(24).max(1))
        {
            let [a, b, c] = tri.map(|i| self.vertices[i as usize]);
            let x = unit(sub(b, a));
            let normal = cross(x, sub(c, a));
            if norm(normal) < 1e-12 {
                continue;
            }
            let z = unit(normal);
            let candidate = frame(x, cross(z, x), z, [0.; 3]);
            let inv = inverse(candidate);
            let bounds = Bounds::from_points(self.vertices.iter().map(|p| rot(inv, *p)))?;
            if volume(bounds) < volume(best) {
                best = bounds;
                axes = candidate;
            }
        }
        Some((mul(axes, translate(best.center())), scale(best.size(), 0.5)))
    }

    pub fn convex_points(&self) -> ColliderShape {
        let mut points_m = Vec::new();
        for n in 0..27 {
            let d = [n % 3, n / 3 % 3, n / 9].map(|i| f64::from(i) - 1.);
            if n != 13
                && let Some(p) = self
                    .vertices
                    .iter()
                    .max_by(|a, b| dot(**a, d).total_cmp(&dot(**b, d)))
                && !points_m.contains(p)
            {
                points_m.push(*p);
            }
        }
        ColliderShape::ConvexPoints { points_m }
    }

    pub(crate) fn volume_and_centroid(&self) -> Option<(f64, V)> {
        use rapier3d_f64::{
            math::Vector, parry::mass_properties::details::trimesh_signed_volume_and_center_of_mass,
        };
        if self.vertices.len() < 4
            || self
                .triangles
                .iter()
                .flatten()
                .any(|&i| i as usize >= self.vertices.len())
        {
            return None;
        }
        let points: Vec<_> = self.vertices.iter().copied().map(Vector::from).collect();
        let (volume, center) = trimesh_signed_volume_and_center_of_mass(&points, &self.triangles);
        (volume.is_finite() && volume.abs() > 1e-12 && center.is_finite())
            .then_some((volume.abs(), center.to_array()))
    }
}

#[test]
fn mesh_mass_is_winding_independent_and_bad_indices_are_rejected() {
    let mut mesh = TriangleMesh {
        vertices: vec![[0.; 3], X, Y, Z],
        triangles: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        transform: ID,
        name: String::new(),
        occurrence: vec![],
    };
    for _ in 0..2 {
        let (volume, center) = mesh.volume_and_centroid().unwrap();
        assert!((volume - 1. / 6.).abs() < 1e-12);
        assert!(norm(sub(center, [0.25; 3])) < 1e-12);
        for triangle in &mut mesh.triangles {
            triangle.swap(1, 2);
        }
    }
    mesh.triangles[0][0] = 4;
    assert!(mesh.volume_and_centroid().is_none());
}
