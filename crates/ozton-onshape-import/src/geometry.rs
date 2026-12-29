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
            let d = [n % 3, n / 3 % 3, n / 9].map(|i| i as f64 - 1.);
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
        let origin = *self.vertices.first()?;
        let mut signed_vol6 = 0.0;
        let mut moment = [0.0; 3];
        for tri in &self.triangles {
            let a = sub(self.vertices[tri[0] as usize], origin);
            let b = sub(self.vertices[tri[1] as usize], origin);
            let c = sub(self.vertices[tri[2] as usize], origin);
            let dv6 = dot(a, cross(b, c));
            signed_vol6 += dv6;
            for k in 0..3 {
                moment[k] += dv6 * (a[k] + b[k] + c[k]);
            }
        }
        let vol = signed_vol6.abs() / 6.0;
        if !vol.is_finite() || vol <= 1e-12 {
            return None;
        }
        let centroid = std::array::from_fn(|k| origin[k] + moment[k] / (4.0 * signed_vol6));
        centroid
            .into_iter()
            .all(f64::is_finite)
            .then_some((vol, centroid))
    }
}
