use std::collections::BTreeMap;

use ozton_simulator::{protocol::BodyPose, ColliderShape, SimRobotSpec};

use super::{rigid_transform, z_up_to_view};
use crate::render3d::{draw_box, Color, Mat4, Vec3};

pub(super) struct Net {
    pub(super) id: String,
    pub(super) legacy: bool,
    body_id: String,
    rest: Mat4,
    strips: Vec<(Mat4, Vec3)>,
}

impl Net {
    pub(super) fn load(spec: &SimRobotSpec) -> Vec<Self> {
        spec.components
            .rubber_band_nets
            .iter()
            .filter_map(|(id, net)| Some((id, true, net.geometry(spec).ok()?)))
            .chain(
                spec.components
                    .rubber_bands
                    .iter()
                    .filter_map(|(id, band)| {
                        Some((
                            id,
                            false,
                            band.route.as_ref()?.geometry(spec, band.spec?.model).ok()?,
                        ))
                    }),
            )
            .filter_map(|(id, legacy, geometry)| {
                let body = spec
                    .bodies
                    .iter()
                    .find(|body| body.id == geometry.body_id)?;
                let strips = geometry
                    .strips
                    .into_iter()
                    .filter_map(|strip| {
                        let ColliderShape::Box { half_extents_m } = strip.shape else {
                            return None;
                        };
                        Some((
                            rigid_transform(
                                strip.local_pos_m.map(|x| x as f32),
                                strip.local_quat_xyzw.map(|x| x as f32),
                            ),
                            Vec3::from_array(half_extents_m.map(|x| (2.0 * x) as f32)),
                        ))
                    })
                    .collect();
                Some(Self {
                    id: id.clone(),
                    legacy,
                    body_id: body.id.clone(),
                    rest: z_up_to_view()
                        * rigid_transform(
                            body.initial_pos_local_m.map(|x| x as f32),
                            body.initial_quat_xyzw.map(|x| x as f32),
                        ),
                    strips,
                })
            })
            .collect()
    }

    pub(super) fn ray_hit(&self, world: Mat4, origin: Vec3, step: Vec3) -> Option<f32> {
        self.strips
            .iter()
            .filter_map(|&(strip, size)| {
                let inv = (world * self.rest * strip).inverse();
                let half = size * 0.5;
                crate::scene::field_picking::ray_hits_aabb(
                    inv.transform_point3(origin),
                    inv.transform_vector3(step),
                    -half,
                    half,
                )
            })
            .min_by(f32::total_cmp)
    }

    pub(super) fn draw(
        &self,
        chassis_in_view: Mat4,
        body_to_view: Mat4,
        poses: Option<&BTreeMap<String, BodyPose>>,
        tint: Option<Color>,
    ) {
        let transform = poses
            .and_then(|poses| poses.get(&self.body_id))
            .map_or(chassis_in_view * self.rest, |pose| {
                body_to_view * rigid_transform(pose.position_m, pose.rotation_xyzw)
            });
        let color = tint.unwrap_or(Color::new(0.88, 0.31, 0.09, 1.0));
        let loops = poses
            .and_then(|map| map.values().find(|body| !body.rubber_band_loops.is_empty()))
            .map(|body| &body.rubber_band_loops);
        for (i, &(strip, size)) in self.strips.iter().enumerate() {
            if let Some(samples) = loops
                .and_then(|map| {
                    if self.legacy {
                        map.get(&format!("net/{}/{}", self.id, i / 8))
                    } else {
                        map.get(&self.id)
                    }
                })
                .filter(|samples| i % 4 == 0 && samples.len() >= 4)
            {
                let half = samples.len() / 2;
                let span = if i % 8 == 0 {
                    &samples[..half]
                } else {
                    &samples[half..]
                };
                let mounted = transform * strip;
                for pair in span.windows(2) {
                    let a = body_to_view.transform_point3(Vec3::from_array(pair[0]));
                    let b = body_to_view.transform_point3(Vec3::from_array(pair[1]));
                    if let Some(segment) = span_frame(mounted, a, b) {
                        draw_box(segment, Vec3::new(a.distance(b), size.y, size.z), color);
                    }
                }
                continue;
            }
            draw_box(transform * strip, size, color);
        }
    }
}

/// Bend the installed strip toward the sampled tangent, retaining the roll
/// of the groove around the axle even when the tangent stays unchanged.
fn span_frame(mounted: Mat4, a: Vec3, b: Vec3) -> Option<Mat4> {
    let tangent = (b - a).try_normalize()?;
    let axis = mounted.x_axis.truncate().normalize();
    let bend = glam::Quat::from_rotation_arc(axis, tangent);
    let width = bend * mounted.y_axis.truncate().normalize();
    let normal = tangent.cross(width).normalize();
    Some(Mat4::from_cols(
        tangent.extend(0.),
        normal.cross(tangent).extend(0.),
        normal.extend(0.),
        ((a + b) * 0.5).extend(1.),
    ))
}

#[test]
fn sampled_span_turns_with_the_groove_and_follows_deflection() {
    let mounted = Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2);
    for end in [Vec3::X, Vec3::X + Vec3::Y] {
        let frame = span_frame(mounted, Vec3::ZERO, end).unwrap();
        assert!(frame
            .transform_vector3(Vec3::X)
            .abs_diff_eq(end.normalize(), 1e-6));
        assert!(frame.transform_vector3(Vec3::Y).abs_diff_eq(Vec3::Z, 1e-6));
    }
    assert!(span_frame(mounted, Vec3::X, Vec3::X).is_none());
}
