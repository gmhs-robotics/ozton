//! Live frames carry the solver's actual contacts. CAD uses the same path at rest.
use ozton_robot_model::components::mechanical::cable::CablePath;

use super::*;

pub(super) struct Line {
    id: String,
    path: CablePath,
    diameter: f32,
}

impl RobotModel {
    pub(crate) fn setup_strings(&self) -> impl Iterator<Item = (&str, &CablePath)> {
        self.rigging
            .iter()
            .map(|line| (line.id.as_str(), &line.path))
    }
}

impl Line {
    pub(super) fn load(spec: &SimRobotSpec) -> Result<Vec<Self>, crate::HubError> {
        spec.components
            .cables
            .iter()
            .map(|(id, cable)| {
                Ok(Self {
                    id: id.clone(),
                    path: CablePath::new(cable, spec)?,
                    diameter: cable.rope.properties().0 as f32,
                })
            })
            .collect()
    }

    pub(super) fn draw(&self, world: Mat4, view: Mat4, poses: Option<&BTreeMap<String, BodyPose>>) {
        let transform = if poses.is_some() {
            view
        } else {
            world * z_up_to_view()
        };
        let color = Color::new(0.84, 0.87, 0.91, 1.);
        if let Some(segments) =
            poses.and_then(|map| map.values().find_map(|p| p.cable_segments.get(&self.id)))
        {
            draw_string(segments, transform, self.diameter, color);
            return;
        }
        let mut segments = Vec::new();
        self.path.segments(
            |id| {
                let body = poses?.get(id)?;
                Some((
                    body.position_m.map(f64::from),
                    body.rotation_xyzw.map(f64::from),
                ))
            },
            |a, b| segments.push([a, b].map(|p| p.map(|x| x as f32))),
        );
        draw_string(&segments, transform, self.diameter, color);
    }
}

/// Sweep a round cross section along each connected run of the string.
pub(crate) fn draw_string(
    segments: &[[[f32; 3]; 2]],
    transform: Mat4,
    diameter: f32,
    color: Color,
) {
    let mut points = Vec::<Vec3>::new();
    for &[a, b] in segments {
        let [a, b] = [a, b].map(Vec3::from_array);
        if a == b {
            continue;
        }
        if points.last().is_none_or(|p| p.distance_squared(a) > 1e-14) {
            draw_run(&points, transform, diameter, color);
            points.clear();
            points.push(a);
        }
        points.push(b);
    }
    draw_run(&points, transform, diameter, color);
}

fn draw_run(points: &[Vec3], transform: Mat4, diameter: f32, color: Color) {
    use glam::Quat;

    use crate::models::gpu::GpuVertex;

    const SIDES: usize = 8;
    if points.len() < 2 {
        return;
    }
    let mut tangent = (points[1] - points[0]).normalize();
    let mut radial = tangent.any_orthonormal_vector();
    let rings: Vec<_> = points
        .iter()
        .enumerate()
        .map(|(i, &point)| {
            let incoming = i.checked_sub(1).map(|j| (point - points[j]).normalize());
            let outgoing = points.get(i + 1).map(|p| (*p - point).normalize());
            let next = (incoming.unwrap_or(Vec3::ZERO) + outgoing.unwrap_or(Vec3::ZERO))
                .normalize_or(tangent);
            radial = Quat::from_rotation_arc(tangent, next) * radial;
            tangent = next;
            let side = tangent.cross(radial);
            std::array::from_fn::<_, SIDES, _>(|j| {
                let angle = std::f32::consts::TAU * j as f32 / SIDES as f32;
                let (sin, cos) = angle.sin_cos();
                let normal = radial * cos + side * sin;
                GpuVertex::lit(
                    transform
                        .transform_point3(point + normal * (diameter * 0.5))
                        .to_array(),
                    transform.transform_vector3(normal).to_array(),
                    color.to_f32_array(),
                    0.,
                    0.65,
                )
            })
        })
        .collect();
    record_triangles(rings.windows(2).flat_map(|pair| {
        (0..SIDES).flat_map(move |j| {
            let k = (j + 1) % SIDES;
            let a = &pair[0];
            let b = &pair[1];
            [a[j], a[k], b[j], a[k], b[k], b[j]]
        })
    }));
}
