use std::collections::BTreeMap;

use ozton_simulator::{
    components::mechanical::rubber_band::{LoopGeometry, RubberBandModel},
    protocol::BodyPose,
    SimRobotSpec,
};

use super::{rigid_transform, z_up_to_view};
use crate::{
    models::gpu::GpuVertex,
    render3d::{record_triangles, Color, Mat4, Vec3},
};

pub(super) struct Band {
    pub(super) id: String,
    section_m: [f32; 2],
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
                if band.route.is_some() {
                    return None;
                }
                let model = band
                    .spec
                    .map_or(RubberBandModel::OfficeDepot64Crepe, |spec| spec.model);
                let entry = model.entry();
                let strands = band.spec.map_or(1., |spec| {
                    f64::from(spec.effective_count()) * f64::from(spec.effective_wraps())
                });
                let section_m = [entry.width_m as f32, (entry.thickness_m * strands) as f32];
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
                    section_m,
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

    pub(super) fn ray_hit(&self, world: Mat4, origin: Vec3, step: Vec3) -> Option<f32> {
        triangles(&self.rest_points, world * z_up_to_view(), self.section_m)
            .filter_map(|triangle| super::super::gpu::ray_triangle(origin, step, triangle, false))
            .min_by(f32::total_cmp)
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
            let color = color.to_f32_array();
            record_triangles(
                triangles(points, transform, self.section_m).flat_map(|[a, b, c]| {
                    let normal = (b - a).cross(c - a).normalize_or_zero().to_array();
                    [a, b, c]
                        .map(|point| GpuVertex::lit(point.to_array(), normal, color, 0.0, 0.82))
                }),
            );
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

/// Extrude a flat belt around the loop. The width follows the mounting axis and the
/// thinner dimension follows the bend. Both rendering and picking use these faces.
fn triangles(
    points: &[[f32; 3]],
    transform: Mat4,
    [width, thickness]: [f32; 2],
) -> impl Iterator<Item = [Vec3; 3]> {
    let len = points.len();
    let point = |i: usize| transform.transform_point3(Vec3::from_array(points[i]));
    let rings: Vec<_> = if len < 4 {
        Vec::new()
    } else {
        let direction = (point(len / 2 - 1) - point(0)).normalize_or(Vec3::Y);
        let width_axis = direction
            .cross(point(len - 1) - point(0))
            .normalize_or(direction.any_orthonormal_vector());
        (0..len)
            .map(|i| {
                let center = point(i);
                let incoming = (center - point((i + len - 1) % len)).normalize_or_zero();
                let outgoing = (point((i + 1) % len) - center).normalize_or_zero();
                let tangent = (incoming + outgoing).normalize_or(outgoing.normalize_or(direction));
                let wide = (width_axis - tangent * width_axis.dot(tangent))
                    .normalize_or(tangent.any_orthonormal_vector());
                let thin = tangent.cross(wide);
                let w = wide * (width * 0.5);
                let t = thin * (thickness * 0.5);
                [
                    center + w + t,
                    center - w + t,
                    center - w - t,
                    center + w - t,
                ]
            })
            .collect()
    };
    (0..rings.len()).flat_map(move |i| {
        let a = rings[i];
        let b = rings[(i + 1) % len];
        (0..4).flat_map(move |j| {
            let k = (j + 1) % 4;
            [[a[j], a[k], b[j]], [a[k], b[k], b[j]]]
        })
    })
}
