use std::collections::BTreeMap;

use ozton_sim_core::{protocol::BodyPose, ColliderShape, SimRobotSpec};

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
                crate::shell::context_menus::hit_test::ray_aabb_enter(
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
        for &(strip, size) in &self.strips {
            draw_box(transform * strip, size, color);
        }
    }
}
