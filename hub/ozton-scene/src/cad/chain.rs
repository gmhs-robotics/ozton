//! GPU geometry for the shared simulator chain route.
pub use ozton_robot_model::components::mechanical::chain::*;
mod geometry {
    use glam::Vec3;

    use super::{HALF_SPAN, ROLLER_RADIUS};

    // Dimensions of the molded bearing and pin in the 276-2172 export, in metres.
    const PIN_RADIUS: f32 = 0.0015;
    const PIN_HALF_LENGTH: f32 = 0.00727;
    const BEARING: f32 = super::BEARING_RADIUS;
    const DIAGONAL: f32 = BEARING * std::f32::consts::FRAC_1_SQRT_2;
    const HALF_WAIST: f32 = 0.002;

    /// Indexed viewport geometry. The original CAD remains the source for picking,
    /// mass properties and full-resolution rendering.
    #[derive(Default)]
    pub struct LinkMesh {
        pub vertices: Vec<(Vec3, Vec3)>,
        pub indices: Vec<u32>,
    }

    impl LinkMesh {
        /// Switch only when the 1 mm shoulder taper of a plate is subpixel.
        pub const ERROR_M: f32 = BEARING - HALF_WAIST;

        pub(super) fn build(route: &[Vec3], axial: Vec3) -> Self {
            Self::links(route, axial, route.len())
        }

        /// The local X axis runs from one pin to the next and Z follows the axle.
        pub fn single(pitch: f32) -> Self {
            Self::links(&[Vec3::ZERO, Vec3::X * pitch], Vec3::Z, 1)
        }

        fn links(route: &[Vec3], axial: Vec3, count: usize) -> Self {
            let mut mesh = Self::default();
            for (&start, &end) in route.iter().zip(route.iter().cycle().skip(1)).take(count) {
                let span = end - start;
                let along = span.normalize();
                let up = axial.cross(along);
                // 276-2172 cross sections in metres. Keep the roller and the pin
                // heads round, and the offset inner and outer forks distinct.
                let ring: [Vec3; 12] = std::array::from_fn(|i| {
                    let (s, c) = (std::f32::consts::TAU * i as f32 / 12.).sin_cos();
                    along * c + up * s
                });
                mesh.extrude(
                    &ring.map(|v| start + v * ROLLER_RADIUS),
                    axial,
                    -HALF_SPAN,
                    HALF_SPAN,
                );
                mesh.extrude(
                    &ring.map(|v| start + v * PIN_RADIUS),
                    axial,
                    -PIN_HALF_LENGTH,
                    PIN_HALF_LENGTH,
                );

                // Round the bearing ends of the plates and taper to the 4 mm
                // waist. The two halves overlap at the step between the forks.
                for (origin, direction, inner, outer) in [
                    (start, 1., HALF_SPAN, 0.00555),
                    (end, -1., 0.0055, super::OUTER_HALF_WIDTH),
                ] {
                    let waist = span.length() * 0.6;
                    let outline = [
                        (waist, -HALF_WAIST),
                        (waist, HALF_WAIST),
                        (0., BEARING),
                        (-DIAGONAL, DIAGONAL),
                        (-BEARING, 0.),
                        (-DIAGONAL, -DIAGONAL),
                        (0., -BEARING),
                    ]
                    .map(|(x, y)| origin + (along * x + up * y) * direction);
                    mesh.extrude(&outline, axial, inner, outer);
                    mesh.extrude(&outline, axial, -outer, -inner);
                }
            }
            mesh
        }

        // Convex section wound about the positive pin axis. Keep separate normals
        // across the rim and each facet to preserve highlights on small links.
        fn extrude(&mut self, outline: &[Vec3], axis: Vec3, low: f32, high: f32) {
            let base = self.vertices.len() as u32;
            let count = outline.len() as u32;
            for (offset, normal) in [(low, -axis), (high, axis)] {
                self.vertices
                    .extend(outline.iter().map(|&p| (p + axis * offset, normal)));
            }
            let top = base + count;
            for i in 1..count - 1 {
                self.indices
                    .extend([base, base + i + 1, base + i, top, top + i, top + i + 1]);
            }
            for (&a, &b) in outline.iter().zip(outline.iter().cycle().skip(1)) {
                let normal = (b - a).cross(axis).normalize();
                let i = self.vertices.len() as u32;
                self.vertices.extend(
                    [
                        a + axis * low,
                        b + axis * low,
                        b + axis * high,
                        a + axis * high,
                    ]
                    .map(|p| (p, normal)),
                );
                self.indices.extend([i, i + 1, i + 2, i, i + 2, i + 3]);
            }
        }
    }
}
pub use geometry::LinkMesh;

pub trait ViewportMesh {
    fn mesh(&self) -> LinkMesh;
}
impl ViewportMesh for Route {
    fn mesh(&self) -> LinkMesh {
        LinkMesh::build(self.pins(), self.axis())
    }
}

#[cfg(test)]
mod tests;
