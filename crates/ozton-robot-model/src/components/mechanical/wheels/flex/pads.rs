use std::{
    collections::BTreeMap,
    f64::consts::{PI, TAU},
};

use glam::{Mat4, Vec3};
use serde::{Deserialize, Serialize};

use super::FlexWheel;
use crate::{
    BodySpec, ColliderShape,
    spec::parts::{Part, pose},
};

/// Equally spaced patches of rubber, measured in the cylinder's local XY plane.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pads {
    count: u8,
    pub(super) center_rad: f64,
    span_rad: f64,
}

impl Pads {
    pub(super) fn valid(self) -> bool {
        self.count >= 2
            && self.center_rad.is_finite()
            && self.span_rad > 0.
            && self.span_rad < TAU / f64::from(self.count)
    }

    pub(crate) fn install(
        profiles: &mut BTreeMap<String, FlexWheel>,
        bodies: &mut [BodySpec],
        parts: &[Part<'_>],
        bytes: &[u8],
    ) {
        for part in parts {
            let Some(wheel) = profiles.get_mut(&FlexWheel::key(&part.path)) else {
                continue;
            };
            let Some(body) = bodies.iter_mut().find(|body| body.id == part.body) else {
                continue;
            };
            let Some(collider) = body
                .colliders
                .iter_mut()
                .find(|c| c.occurrence == part.path)
            else {
                continue;
            };
            let ColliderShape::Cylinder { radius_m, .. } = collider.shape else {
                continue;
            };
            let mount = pose(collider.local_pos_m, collider.local_quat_xyzw);
            let world = pose(body.initial_pos_local_m, body.initial_quat_xyzw) * mount;
            let local = world.inverse() * part.world;
            wheel.pads = Self::from_mesh(part, bytes, local, radius_m);
            if wheel.pads.is_some() {
                // A cut rim's bounds may be asymmetric about its bore. Once the
                // outer arcs confirm the part origin, recenter only in-plane.
                let offset = local.w_axis.truncate().with_z(0.);
                collider.local_pos_m = mount.transform_point3(offset).as_dvec3().to_array();
            }
        }
    }

    fn from_mesh(part: &Part<'_>, bytes: &[u8], local: Mat4, radius: f64) -> Option<Self> {
        let mut arcs = vec![];
        for primitive in part.mesh.primitives() {
            if primitive.mode() != gltf::mesh::Mode::Triangles {
                return None;
            }
            let reader = primitive.reader(|buffer| (buffer.index() == 0).then_some(bytes));
            let angles: Vec<_> = reader
                .read_positions()?
                .map(|point| {
                    let v = local.transform_vector3(Vec3::from(point)).as_dvec3();
                    ((v.x.hypot(v.y) - radius).abs() < 1e-5).then(|| v.y.atan2(v.x))
                })
                .collect();
            let indices: Vec<_> = match reader.read_indices() {
                Some(indices) => indices.into_u32().collect(),
                None => (0..u32::try_from(angles.len()).ok()?).collect(),
            };
            for &[a, b, c] in indices.as_chunks::<3>().0 {
                let [Some(a), Some(b), Some(c)] =
                    [a, b, c].map(|i| angles.get(i as usize).copied().flatten())
                else {
                    continue;
                };
                // Only triangles on the outer cylindrical wall span tread.
                // Unwrap each face about one vertex before joining adjacent arcs.
                let relative = |angle: f64| (angle - a + PI).rem_euclid(TAU) - PI;
                let lo = relative(b).min(relative(c)).min(0.);
                let hi = relative(b).max(relative(c)).max(0.);
                let start = (a + lo).rem_euclid(TAU);
                arcs.push((start, start + hi - lo));
            }
        }
        Self::from_arcs(arcs)
    }

    fn from_arcs(mut arcs: Vec<(f64, f64)>) -> Option<Self> {
        const EPSILON: f64 = 1e-4;
        arcs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut gaps = vec![];
        let start = arcs.first()?.0;
        let mut end = start;
        for (a, b) in arcs.into_iter().chain([(start + TAU, start + TAU)]) {
            if a - end > EPSILON {
                gaps.push((end, a));
            }
            end = end.max(b);
        }
        let count = u8::try_from(gaps.len()).ok()?;
        let &(first, last) = gaps.first()?;
        let pitch = TAU / f64::from(count);
        let pads = Self {
            count,
            center_rad: (first + last + pitch) / 2.,
            span_rad: pitch - (last - first),
        };
        (pads.valid()
            && gaps.iter().enumerate().all(|(i, &(a, b))| {
                let offset = i as f64 * pitch;
                (a - first - offset).abs() < EPSILON && (b - last - offset).abs() < EPSILON
            }))
        .then_some(pads)
    }

    pub(super) fn segment(self, radius: f64, height: f64, angle: f64) -> (f64, f64, f64) {
        let pitch = TAU / f64::from(self.count);
        let mut start =
            (self.center_rad - self.span_rad / 2. + angle).rem_euclid(pitch) - pitch - angle;
        // Integrate indentation over the projected chord only where a pad
        // intersects it. Its derivative is the occupied chord length.
        let primitive = |theta: f64| {
            let (sin, cos) = theta.sin_cos();
            let depth = (radius * cos - height).max(0.);
            // First moment of indentation along the chord, with zero at
            // the uncompressed edge to avoid cancellation in shallow patches.
            (
                radius * (0.5 * radius * (theta + sin * cos) - height * sin),
                radius * sin,
                -depth * depth * (0.5 * height + depth / 3.),
            )
        };
        let mut area = 0.;
        let mut chord = 0.;
        let mut moment = 0.;
        while start < angle {
            let lo = start.max(-angle);
            let hi = (start + self.span_rad).min(angle);
            if hi > lo {
                let (a, x, left) = primitive(lo);
                let (b, y, right) = primitive(hi);
                area += b - a;
                chord += y - x;
                moment += right - left;
            }
            start += pitch;
        }
        (area.max(0.), chord, moment)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wrapped_rim_repeats_and_only_loads_occupied_chords() {
        let pitch = TAU / 3.;
        let half_span = 35.56_f64.to_radians();
        let mut arcs = vec![];
        for center in [0., pitch, 2. * pitch] {
            let start = (center - half_span).rem_euclid(TAU);
            arcs.push((start, start + half_span));
            arcs.push((center, center + half_span));
        }
        let pads = Pads::from_arcs(arcs).unwrap();
        assert_eq!(pads.count, 3);
        assert!((pads.span_rad - 2. * half_span).abs() < 1e-8);
        let mut wheel = FlexWheel::detect("217-6350").unwrap();
        let radius = 0.0206375;
        let solid = wheel.tread(radius, 0.0127);
        wheel.pads = Some(pads);
        let tread = wheel.tread(radius, 0.0127);
        let gap = tread.facing(pitch / 2.);
        assert_eq!(gap.response(0.001), (0., 0.));
        for center in [0., pitch, -pitch] {
            let pad = tread.facing(center);
            assert!((pad.response(0.001).0 - solid.response(0.001).0).abs() < 1e-8);
        }
        let left = tread.facing(half_span).pressure_offset(0.001);
        let right = tread.facing(-half_span).pressure_offset(0.001);
        assert!(left < 0. && (left + right).abs() < 1e-10);
        assert_eq!(gap.pressure_offset(0.001), 0.);
        let depth = 0.004;
        let (force, stiffness) = gap.response(depth);
        assert!(force > 0. && force < solid.response(depth).0);
        let step = 1e-8;
        let derivative =
            (gap.response(depth + step).0 - gap.response(depth - step).0) / (2. * step);
        assert!((derivative / stiffness - 1.).abs() < 1e-6);
    }

    #[test]
    fn continuous_and_irregular_rims_do_not_generate_periodic_gaps() {
        assert!(Pads::from_arcs(vec![(0., PI), (PI, TAU)]).is_none());
        assert!(Pads::from_arcs(vec![(0., 1.), (PI, PI + 2.)]).is_none());
    }
}
