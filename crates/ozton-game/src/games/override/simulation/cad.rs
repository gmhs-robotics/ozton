//! CAD contact surfaces shared by every instance of each field part.
use std::sync::OnceLock;

use rapier3d_f64::{parry::shape::TriMeshFlags, prelude::*};

static DATA: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/collision.bin"));
include!(concat!(env!("OUT_DIR"), "/collision.rs"));

pub(crate) struct CadMesh {
    start: usize,
    index_start: usize,
    end: usize,
    shape: OnceLock<SharedShape>,
}

impl CadMesh {
    const fn new(start: usize, index_start: usize, end: usize) -> Self {
        Self {
            start,
            index_start,
            end,
            shape: OnceLock::new(),
        }
    }

    #[expect(
        clippy::expect_used,
        reason = "embedded CAD is validated at build time"
    )]
    pub(crate) fn shape(&self, scale: Vector) -> SharedShape {
        let build = || {
            let vertices = DATA[self.start..self.index_start]
                .as_chunks::<12>()
                .0
                .iter()
                .map(|vertex| {
                    let [x, y, z] = vertex.as_chunks::<4>().0 else {
                        unreachable!("three coordinates per vertex");
                    };
                    Vector::new(
                        f64::from(f32::from_le_bytes(*x)),
                        f64::from(f32::from_le_bytes(*y)),
                        f64::from(f32::from_le_bytes(*z)),
                    ) * scale
                })
                .collect();
            let indices = DATA[self.index_start..self.end]
                .as_chunks::<12>()
                .0
                .iter()
                .map(|triangle| {
                    let [a, b, c] = triangle.as_chunks::<4>().0 else {
                        unreachable!("three indices per triangle");
                    };
                    [a, b, c].map(|bytes| u32::from_le_bytes(*bytes))
                })
                .collect();
            SharedShape::trimesh_with_flags(
                vertices,
                indices,
                TriMeshFlags::FIX_INTERNAL_EDGES_TWO_SIDED
                    | TriMeshFlags::DELETE_DEGENERATE_TRIANGLES,
            )
            .expect("nonempty field CAD mesh")
        };
        if scale == Vector::ONE {
            self.shape.get_or_init(build).clone()
        } else {
            build()
        }
    }
}

#[expect(
    clippy::expect_used,
    reason = "each sheet must have a solid cross section"
)]
fn panels(sheets: &[&[[f64; 3]]]) -> SharedShape {
    SharedShape::compound(
        sheets
            .iter()
            .map(|panel| {
                let vertices: Vec<_> = panel.iter().copied().map(Vector::from).collect();
                (
                    Pose::IDENTITY,
                    SharedShape::convex_hull(&vertices).expect("solid loader panel"),
                )
            })
            .collect(),
    )
}

pub(crate) fn chute() -> SharedShape {
    static BODY: OnceLock<SharedShape> = OnceLock::new();
    BODY.get_or_init(|| panels(CHUTE)).clone()
}

pub(crate) fn rail() -> SharedShape {
    static GUIDE: OnceLock<SharedShape> = OnceLock::new();
    GUIDE.get_or_init(|| panels(RAIL)).clone()
}
