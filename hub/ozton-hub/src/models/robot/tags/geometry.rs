use std::ops::RangeInclusive;

use glam::{DVec2 as V, DVec3};

use super::PLANE;

#[derive(Clone, Copy)]
pub(super) struct Bounds {
    min: V,
    max: V,
}

impl Bounds {
    fn of(points: impl Iterator<Item = V>) -> Self {
        points.fold(
            Self {
                min: V::splat(f64::INFINITY),
                max: V::splat(f64::NEG_INFINITY),
            },
            |bounds, p| Self {
                min: bounds.min.min(p),
                max: bounds.max.max(p),
            },
        )
    }

    pub(super) fn square(center: V, half: f64) -> Self {
        Self {
            min: center - half,
            max: center + half,
        }
    }

    pub(super) fn from_corners(min: V, max: V) -> Self {
        Self { min, max }
    }

    pub(super) fn overlaps(self, other: Self) -> bool {
        // A shared edge is OK for two printed borders.
        self.min.cmplt(other.max).all() && self.max.cmpgt(other.min).all()
    }

    fn contains(self, p: V) -> bool {
        self.min.cmple(p).all() && self.max.cmpge(p).all()
    }
}

#[derive(Clone, Copy)]
pub(super) struct Triangle {
    vertices: [DVec3; 3],
    xy: Bounds,
    max_z: f64,
}

impl Triangle {
    pub(super) fn new(vertices: [DVec3; 3]) -> Option<Self> {
        vertices.iter().all(|v| v.is_finite()).then(|| Self {
            vertices,
            xy: Bounds::of(vertices.map(DVec3::truncate).into_iter()),
            max_z: vertices
                .map(|p| p.z)
                .into_iter()
                .fold(f64::NEG_INFINITY, f64::max),
        })
    }

    fn normal(self) -> DVec3 {
        let [a, b, c] = self.vertices;
        (b - a).cross(c - a)
    }

    fn supports(self, p: V) -> bool {
        let [a, b, c] = self.vertices.map(DVec3::truncate);
        self.xy.contains(p)
            && [(a, b), (b, c), (c, a)]
                .into_iter()
                .all(|(a, b)| (b - a).perp_dot(p - a) >= 0.)
    }

    fn blocks(self, bounds: Bounds, height: f64) -> bool {
        if self.max_z <= height || !self.xy.overlaps(bounds) {
            return false;
        }
        // Clip the actual 3D triangle against the print's vertical column.
        // Checking the remaining heights also catches vertical walls and slopes.
        let mut vertices = self.vertices.to_vec();
        for (axis, sign, edge) in [
            (0, -1., bounds.min.x),
            (0, 1., bounds.max.x),
            (1, -1., bounds.min.y),
            (1, 1., bounds.max.y),
        ] {
            let Some(&last) = vertices.last() else {
                return false;
            };
            let mut previous = last;
            let mut clipped = Vec::with_capacity(vertices.len() + 1);
            for next in vertices {
                let a = (previous[axis] - edge) * sign;
                let b = (next[axis] - edge) * sign;
                if (a > 0.) != (b > 0.) {
                    clipped.push(previous.lerp(next, a / (a - b)));
                }
                if b <= 0. {
                    clipped.push(next);
                }
                previous = next;
            }
            vertices = clipped;
        }
        vertices.iter().any(|v| v.z > height)
    }
}

pub(super) struct Part {
    triangles: Vec<Triangle>,
    xy: Bounds,
    max_z: f64,
    fixed: bool,
}

impl Part {
    pub(super) fn new(triangles: Vec<Triangle>, fixed: bool) -> Option<Self> {
        let max_z = triangles.iter().map(|t| t.max_z).reduce(f64::max)?;
        let xy = Bounds::of(triangles.iter().flat_map(|t| [t.xy.min, t.xy.max]));
        Some(Self {
            triangles,
            xy,
            max_z,
            fixed,
        })
    }

    pub(super) fn blocks(&self, bounds: Bounds, height: f64) -> bool {
        // Nearby coplanar geometry on a moving part cannot share the tag plane.
        let threshold = height + if self.fixed { PLANE } else { -PLANE };
        self.max_z > threshold
            && self.xy.overlaps(bounds)
            && self.triangles.iter().any(|t| t.blocks(bounds, threshold))
    }

    pub(super) fn mounts(&self, picked: Option<f64>) -> Vec<Surface> {
        if self.fixed {
            Surface::from_triangles(&self.triangles, picked)
        } else {
            Vec::new()
        }
    }
}

pub(super) struct Surface {
    pub height: f64,
    pub area: f64,
    triangles: Vec<Triangle>,
}

impl Surface {
    fn from_triangles(triangles: &[Triangle], picked: Option<f64>) -> Vec<Self> {
        let mut faces: Vec<_> = triangles
            .iter()
            .copied()
            .filter(|t| {
                let n = t.normal();
                let flat = n.z > 0. && n.truncate().length() <= n.z * 1e-5;
                flat && picked.is_none_or(|height| (t.max_z - height).abs() <= PLANE)
            })
            .collect();
        faces.sort_by(|a, b| a.max_z.total_cmp(&b.max_z));
        let mut surfaces: Vec<Self> = Vec::new();
        for triangle in faces {
            let area = triangle.normal().z / 2.;
            if let Some(surface) = surfaces
                .last_mut()
                .filter(|s| triangle.max_z <= s.height + PLANE)
            {
                surface.area += area;
                surface.triangles.push(triangle);
            } else {
                surfaces.push(Self {
                    height: triangle.max_z,
                    area,
                    triangles: vec![triangle],
                });
            }
        }
        surfaces
    }

    pub(super) fn supports(&self, p: V) -> bool {
        self.triangles.iter().any(|t| t.supports(p))
    }

    pub(super) fn candidates(&self, side: f64, count: usize) -> impl Iterator<Item = V> + '_ {
        let bounds = Bounds::of(self.triangles.iter().flat_map(|t| [t.xy.min, t.xy.max]));
        let axis = |range: RangeInclusive<f64>| {
            let span = range.end() - range.start();
            let cells = ((span / side).floor() as usize).clamp(1, count + 1);
            (0..cells)
                .map(|i| range.start() + ((i as f64 + 0.5) / cells as f64) * span)
                .collect::<Vec<_>>()
        };
        let xs = axis(bounds.min.x..=bounds.max.x);
        let ys = axis(bounds.min.y..=bounds.max.y);
        let center = (count == 1).then_some(bounds.min.midpoint(bounds.max));
        center
            .into_iter()
            .chain(xs.into_iter().flat_map(move |x| {
                let ys = ys.clone();
                ys.into_iter().map(move |y| V::new(x, y))
            }))
            .chain(
                self.triangles
                    .iter()
                    .map(|t| (t.vertices.into_iter().sum::<DVec3>() / 3.).truncate()),
            )
    }
}
