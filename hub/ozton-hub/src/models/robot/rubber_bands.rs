use std::{collections::BTreeMap, f32::consts::TAU};

use ozton_sim_core::{
    components::mechanical::rubber_band::LoopGeometry, protocol::BodyPose, SimRobotSpec,
};

use super::{rigid_transform, z_up_to_view};
use crate::{
    models::gpu::GpuVertex,
    render3d::{record_triangles, Color, Mat4, Vec3},
};

pub(super) struct Band {
    id: String,
    anchors: [(String, Vec3); 2],
    geometry: LoopGeometry,
    rest_points: Vec<[f32; 3]>,
}

impl Band {
    pub(super) fn load(spec: &SimRobotSpec) -> Vec<Self> {
        spec.components
            .rubber_bands
            .iter()
            .filter_map(|(id, band)| {
                let anchors = band.attachment_points(spec).ok()?;
                let rest = anchors.map(|anchor| {
                    let body = spec
                        .bodies
                        .iter()
                        .find(|body| body.id == anchor.body_id)
                        .expect("resolved band body");
                    rigid_transform(
                        body.initial_pos_local_m.map(|x| x as f32),
                        body.initial_quat_xyzw.map(|x| x as f32),
                    )
                });
                let anchors = anchors.map(|anchor| {
                    (
                        anchor.body_id.clone(),
                        Vec3::from_array(anchor.position_body_m.map(|x| x as f32)),
                    )
                });
                let geometry = band.loop_geometry();
                let rest_points = Self::pose_points(geometry, &anchors, rest);
                Some(Self {
                    id: id.clone(),
                    anchors,
                    geometry,
                    rest_points,
                })
            })
            .collect()
    }

    fn pose_points(
        geometry: LoopGeometry,
        anchors: &[(String, Vec3); 2],
        transforms: [Mat4; 2],
    ) -> Vec<[f32; 3]> {
        let positions = [0, 1].map(|i| {
            transforms[i]
                .transform_point3(anchors[i].1)
                .to_array()
                .map(f64::from)
        });
        let right = transforms[0]
            .transform_vector3(Vec3::X)
            .to_array()
            .map(f64::from);
        geometry
            .points(positions, right)
            .into_iter()
            .map(|p| p.map(|x| x as f32))
            .collect()
    }

    pub(super) fn draw(
        &self,
        chassis_in_view: Mat4,
        body_to_view: Mat4,
        poses: Option<&BTreeMap<String, BodyPose>>,
        loops: Option<&BTreeMap<String, Vec<[f32; 3]>>>,
        tint: Option<Color>,
    ) {
        let color = tint.unwrap_or(Color::new(0.55, 0.34, 0.17, 1.0));
        let draw = |points: &[[f32; 3]], transform: Mat4| {
            draw_loop(points, transform, self.geometry.radius_m as f32, color);
        };
        if let Some(points) = loops.and_then(|loops| loops.get(&self.id)) {
            draw(points, body_to_view);
        } else if let Some(transforms) = poses.and_then(|poses| {
            let transform = |i: usize| {
                let pose = poses.get(&self.anchors[i].0)?;
                Some(rigid_transform(pose.position_m, pose.rotation_xyzw))
            };
            Some([transform(0)?, transform(1)?])
        }) {
            let points = Self::pose_points(self.geometry, &self.anchors, transforms);
            draw(&points, body_to_view);
        } else {
            draw(&self.rest_points, chassis_in_view * z_up_to_view());
        }
    }
}

fn draw_loop(points: &[[f32; 3]], transform: Mat4, radius: f32, color: Color) {
    const SIDES: usize = 8;
    if points.len() < 3 {
        return;
    }
    let len = points.len();
    let point = |i: usize| transform.transform_point3(Vec3::from_array(points[i]));
    let color = color.to_f32_array();
    let mut normal = Vec3::ZERO;
    let rings: Vec<[_; SIDES]> = (0..len)
        .map(|i| {
            let center = point(i);
            let incoming = (center - point((i + len - 1) % len)).normalize_or_zero();
            let outgoing = (point((i + 1) % len) - center).normalize_or_zero();
            let tangent = (incoming + outgoing).normalize_or(outgoing.normalize_or(Vec3::X));
            normal = (normal - tangent * normal.dot(tangent))
                .normalize_or(tangent.any_orthonormal_vector());
            let binormal = tangent.cross(normal);
            std::array::from_fn(|side| {
                let (sin, cos) = (TAU * side as f32 / SIDES as f32).sin_cos();
                let outward = normal * cos + binormal * sin;
                GpuVertex::lit(
                    (center + outward * radius).to_array(),
                    outward.to_array(),
                    color,
                    0.0,
                    0.82,
                )
            })
        })
        .collect();
    record_triangles((0..len).flat_map(|i| {
        let next = (i + 1) % len;
        let rings = &rings;
        (0..SIDES).flat_map(move |j| {
            let k = (j + 1) % SIDES;
            let (a, b, c, d) = (rings[i][j], rings[i][k], rings[next][j], rings[next][k]);
            [a, b, c, b, d, c]
        })
    }));
}
