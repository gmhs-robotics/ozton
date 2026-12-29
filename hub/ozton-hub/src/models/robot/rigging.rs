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
        let draw = |[x, y]: [Vec3; 2]| {
            if let Some(dir) = (y - x).try_normalize() {
                draw_box(
                    transform
                        * Mat4::from_rotation_translation(
                            glam::Quat::from_rotation_arc(Vec3::X, dir),
                            (x + y) * 0.5,
                        ),
                    Vec3::new(x.distance(y), self.diameter, self.diameter),
                    Color::new(0.84, 0.87, 0.91, 1.),
                );
            }
        };
        if let Some(segments) =
            poses.and_then(|map| map.values().find_map(|p| p.cable_segments.get(&self.id)))
        {
            for segment in segments {
                draw(segment.map(Vec3::from));
            }
            return;
        }
        self.path.segments(
            |id| {
                let body = poses?.get(id)?;
                Some((
                    body.position_m.map(f64::from),
                    body.rotation_xyzw.map(f64::from),
                ))
            },
            |a, b| draw([a, b].map(|v| Vec3::from(v.map(|n| n as f32)))),
        );
    }
}
