//! Local, metre-space geometry from the same Cadasio exports used by ozton-scene.
use std::collections::BTreeMap;

use crate::parameters::Error;

pub type Point = [f64; 3];
pub const MICRON: f64 = 1e-6;

pub struct Mesh {
    pub points: Vec<Point>,
    pub triangles: Vec<[usize; 3]>,
}

impl Mesh {
    // Identify sheet faces by total planar area, independent of tessellation.
    pub fn plate(
        &self,
        include: impl Fn(Point) -> bool,
        project: impl Fn(Point) -> f64,
    ) -> Result<[f64; 2], Error> {
        let mut triangles = Vec::new();
        for &indices in &self.triangles {
            let points = indices.map(|i| self.points[i]);
            if points.iter().any(|p| !include(*p)) {
                continue;
            }
            let [level, b, c] = points.map(&project);
            if (level - b).abs().max((level - c).abs()) > MICRON {
                continue;
            }
            let edge = |p: Point| -> Point { std::array::from_fn(|i| p[i] - points[0][i]) };
            let [x, y, z] = edge(points[1]);
            let [u, v, w] = edge(points[2]);
            let area = (y * w - z * v).hypot(z * u - x * w).hypot(x * v - y * u);
            if area > 0. {
                triangles.push((level, area));
            }
        }
        triangles.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut faces: Vec<(f64, f64)> = Vec::new();
        for (level, area) in triangles {
            if let Some((h, total)) = faces.last_mut()
                && (level - *h).abs() < MICRON
            {
                *total += area;
            } else {
                faces.push((level, area));
            }
        }
        faces.sort_by(|a, b| b.1.total_cmp(&a.1));
        let [(a, _), (b, _), ..] = faces[..] else {
            return Err("missing parallel plate faces".into());
        };
        Ok([a.min(b), a.max(b)])
    }

    pub fn range(&self, project: impl Fn(Point) -> f64) -> [f64; 2] {
        self.points
            .iter()
            .copied()
            .map(project)
            .fold([f64::INFINITY, f64::NEG_INFINITY], |[lo, hi], value| {
                [lo.min(value), hi.max(value)]
            })
    }

    /// Vertices of a planar cross-section, including intersections inside edges.
    pub fn slice(&self, axis: usize, height: f64) -> impl Iterator<Item = Point> + '_ {
        self.segments(axis, height).flatten()
    }

    pub fn segments(&self, axis: usize, height: f64) -> impl Iterator<Item = [Point; 2]> + '_ {
        self.plane_segments(move |p| p[axis] - height)
    }

    pub fn plane_segments<'a>(
        &'a self,
        distance: impl Fn(Point) -> f64 + Copy + 'a,
    ) -> impl Iterator<Item = [Point; 2]> + 'a {
        self.triangles.iter().filter_map(move |&[a, b, c]| {
            let mut cut = [(a, b), (b, c), (c, a)]
                .into_iter()
                .filter_map(move |(i, j)| {
                    let (p, q) = (self.points[i], self.points[j]);
                    let (u, v) = (distance(p), distance(q));
                    if (u < 0.) == (v < 0.) {
                        return None;
                    }
                    let t = u / (u - v);
                    Some(std::array::from_fn(|k| p[k] + t * (q[k] - p[k])))
                });
            Some([cut.next()?, cut.next()?])
        })
    }
}

pub struct Export {
    path: String,
    meshes: BTreeMap<String, Mesh>,
}

impl Export {
    pub fn open(file: &str) -> Result<Self, Error> {
        let path = format!("fields/override/{file}");
        println!("cargo:rerun-if-changed={path}");
        let doc = gltf::Gltf::open(&path).map_err(|e| format!("{path}: {e}"))?;
        let mut meshes = BTreeMap::new();
        for node in doc.nodes() {
            // A transformed ancestor changes the reference frame just as a
            // transformed child does. Require the converter's baked coordinates.
            let (translation, rotation, scale) = node.transform().decomposed();
            if translation != [0.; 3] || rotation != [0., 0., 0., 1.] || scale != [1.; 3] {
                return Err(format!("{path}: unbaked transform at {:?}", node.name()).into());
            }
            let Some(mesh) = node.mesh() else { continue };
            let name = node
                .name()
                .ok_or_else(|| format!("{path}: unnamed mesh node"))?;
            let mut points = Vec::new();
            let mut triangles = Vec::new();
            for primitive in mesh.primitives() {
                let reader = primitive.reader(|b| match b.source() {
                    gltf::buffer::Source::Bin => doc.blob.as_deref(),
                    _ => None,
                });
                let offset = points.len();
                let positions = reader
                    .read_positions()
                    .ok_or_else(|| format!("{path}: missing positions for {name}"))?;
                points.extend(positions.map(|p| p.map(f64::from)));
                let indices: Vec<_> = match reader.read_indices() {
                    Some(i) => i.into_u32().map(|i| offset + i as usize).collect(),
                    None => (offset..points.len()).collect(),
                };
                if primitive.mode() != gltf::mesh::Mode::Triangles
                    || indices.is_empty()
                    || !indices.len().is_multiple_of(3)
                    || indices.iter().any(|&i| i >= points.len())
                {
                    return Err(format!("{path}: invalid triangle mesh {name}").into());
                }
                triangles.extend_from_slice(indices.as_chunks::<3>().0);
            }
            if points.is_empty() || !points.iter().flatten().all(|x| x.is_finite()) {
                return Err(format!("{path}: empty or non-finite mesh {name}").into());
            }
            if meshes
                .insert(name.to_owned(), Mesh { points, triangles })
                .is_some()
            {
                return Err(format!("{path}: duplicate mesh node {name}").into());
            }
        }
        Ok(Self { path, meshes })
    }

    #[cfg(feature = "simulation")]
    pub fn group<'a>(&'a self, root: &'a str) -> impl Iterator<Item = &'a Mesh> {
        self.meshes.iter().filter_map(move |(name, mesh)| {
            (name == root || name.strip_prefix(root).is_some_and(|s| s.starts_with('_')))
                .then_some(mesh)
        })
    }

    pub fn get(&self, name: &str) -> Result<&Mesh, Error> {
        self.meshes
            .get(name)
            .ok_or_else(|| format!("{}: missing mesh node {name}", self.path).into())
    }
}
