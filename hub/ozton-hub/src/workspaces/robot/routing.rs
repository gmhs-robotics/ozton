//! Pull a free end in a temporary orthographic view of the selected supports.
use glam::{Mat4, Quat, Vec3};
use ozton_robot_model::{
    components::mechanical::cable::{
        route::{connector, support},
        Pull,
    },
    SimRobotSpec,
};

use super::project_point;
use crate::{
    render3d::{Camera, Camera3D, Projection},
    scene, App, HubError,
};

pub(crate) struct Drawing {
    profiles: Vec<Vec<Vec3>>,
    occurrences: Vec<Vec<String>>,
    camera: Camera3D,
    pull: Option<Pull>,
}

fn view(p: [f64; 3]) -> Vec3 {
    let [x, y, z] = p.map(|n| n as f32);
    scene::ground(x, y, z)
}

impl Drawing {
    pub(super) fn new(spec: &SimRobotSpec, ids: &[String]) -> Result<Self, HubError> {
        let poses = spec.starting_poses()?;
        let mut profiles = vec![];
        let mut occurrences = vec![];
        let mut centers = vec![];
        let mut axis = None;
        let mut radius = 0f32;
        for id in ids {
            let c = connector(spec, id)?;
            let b = spec.bodies.iter().find(|b| b.id == c.body_id).unwrap();
            let (pos, rot) = poses
                .get(&b.id)
                .map_or((b.initial_pos_local_m, b.initial_quat_xyzw), |p| {
                    (p.translation.to_array(), p.rotation.to_array())
                });
            let q = Quat::from_array(rot.map(|x| x as f32));
            let origin = Vec3::from(pos.map(|v| v as f32));
            let world = |local: [f64; 3]| {
                let p = origin + q * Vec3::from(local.map(|v| v as f32));
                scene::ground(p.x, p.y, p.z)
            };
            let Some(profile) = support(spec, c) else {
                centers.push(world(c.position_body_m));
                continue;
            };
            let center = world(profile.center.into());
            centers.push(center);
            occurrences.push(profile.occurrence.to_vec());
            let v = q * Vec3::from(profile.axis.to_array().map(|x| x as f32));
            let normal = scene::ground(v.x, v.y, v.z).normalize();
            axis.get_or_insert(normal);
            let r = profile.radius_m as f32;
            radius = radius.max(r);
            let (x, y) = normal.any_orthonormal_pair();
            profiles.push(
                (0..=64)
                    .map(|i| {
                        let (sin, cos) = (i as f32 * std::f32::consts::TAU / 64.).sin_cos();
                        center + r * (x * cos + y * sin)
                    })
                    .collect(),
            );
        }
        let mut normal = axis.unwrap_or(Vec3::X).normalize();
        if normal.dot(Vec3::ONE) < 0. {
            normal = -normal;
        }
        let up = if normal.y.abs() > 0.99 {
            -Vec3::Z
        } else {
            Vec3::Y
        };
        let target = centers.iter().copied().sum::<Vec3>() / centers.len() as f32;
        let extent = centers
            .iter()
            .map(|c| (*c - target).cross(normal).length())
            .fold(0., f32::max);
        let camera = Camera3D {
            target,
            position: target + normal,
            up,
            projection: Projection::Orthographics,
            fovy: ((extent + radius) * 2.5).max(0.04),
            ..Default::default()
        };
        Ok(Self {
            camera,
            occurrences,
            profiles,
            pull: None,
        })
    }

    pub(super) fn occurrences(&self) -> Vec<&[String]> {
        self.occurrences.iter().map(Vec::as_slice).collect()
    }

    pub(crate) fn camera(&self, rect: emath::Rect) -> Camera3D {
        let aspect = rect.width() / rect.height();
        Camera3D {
            aspect: Some(aspect),
            fovy: self.camera.fovy / aspect.min(1.),
            ..self.camera
        }
    }

    pub(super) fn hint(&self) -> &'static str {
        if self.pull.is_none() {
            "Click the start node"
        } else {
            "Pull around the outlines, then click the end node"
        }
    }

    pub(super) fn outlines(&self, matrix: Mat4, rect: emath::Rect) -> Vec<Vec<emath::Pos2>> {
        self.profiles
            .iter()
            .map(|ring| {
                ring.iter()
                    .filter_map(|&p| project_point(matrix, rect, p).map(|(pt, _)| pt))
                    .collect()
            })
            .collect()
    }

    pub(super) fn preview(
        &self,
        matrix: Mat4,
        rect: emath::Rect,
    ) -> Vec<(emath::Pos2, emath::Pos2)> {
        let mut lines = vec![];
        if let Some(pull) = &self.pull {
            pull.segments(|a, b| {
                if let [Some((x, _)), Some((y, _))] =
                    [a, b].map(|p| project_point(matrix, rect, view(p)))
                {
                    lines.push((x, y));
                }
            });
        }
        lines
    }

    pub(crate) fn pointer(&mut self, rect: emath::Rect, at: emath::Pos2) {
        if !rect.contains(at) {
            return;
        }
        let matrix = self.camera(rect).matrix();
        let Some(pull) = &mut self.pull else { return };
        let delta = at - rect.center();
        let z = matrix.project_point3(self.camera.target).z;
        let p = matrix.inverse().project_point3(Vec3::new(
            2. * delta.x / rect.width(),
            -2. * delta.y / rect.height(),
            z,
        ));
        pull.move_to([p.x, -p.z, p.y].map(f64::from));
    }
}

impl App {
    pub(crate) fn string_node(&mut self, id: &str) -> Result<(), HubError> {
        let ui = &mut self.robot_ui;
        let drawing = ui.drawing.as_mut().ok_or("Select nodes first.")?;
        if !ui.connectors.iter().any(|node| node == id) {
            return Err("Pick a selected node.".into());
        }
        let spec = self.sim_config.preview_spec().ok_or("Load CAD first.")?;
        if let Some(pull) = &mut drawing.pull {
            let line = pull.finish(spec, id)?;
            self.sim_config.add_string(line)?;
            ui.clear_modes();
        } else {
            drawing.pull = Some(Pull::new(spec, &ui.connectors, id)?);
        }
        Ok(())
    }
}
