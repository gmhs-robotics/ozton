use std::collections::BTreeMap;

use ozton_sim_core::{protocol::BodyPose, ColliderShape, SimRobotSpec};

use super::{rigid_transform, z_up_to_view};
use crate::render3d::{draw_box, Color, Mat4, Vec3};

pub(super) struct Net {
    body_id: String,
    rest: Mat4,
    strips: Vec<(Mat4, Vec3)>,
}

impl Net {
    pub(super) fn load(spec: &SimRobotSpec) -> Vec<Self> {
        spec.components
            .rubber_band_nets
            .values()
            .filter_map(|net| net.geometry(spec).ok())
            .chain(
                spec.components
                    .rubber_bands
                    .values()
                    .filter_map(|band| band.route.as_ref()?.geometry(spec, band.spec?.model).ok()),
            )
            .filter_map(|geometry| {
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
