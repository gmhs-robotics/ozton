//! Project only the gizmos belonging to the current inspector.
use emath::Pos2;
use glam::{Mat4, Quat, Vec3};
use ozton_robot_model::ColliderShape;

use super::{project_point, RobotSection};
use crate::{scene, App};

#[derive(Default)]
pub(super) struct Overlay {
    pub labels: Vec<(Pos2, String)>,
    pub lines: Vec<(Pos2, Pos2)>,
}

fn frame(t: [f64; 3], r: [f64; 4]) -> Mat4 {
    Mat4::from_rotation_translation(
        Quat::from_array(r.map(|x| x as f32)),
        Vec3::from(t.map(|x| x as f32)),
    )
}

impl App {
    pub(super) fn robot_overlay(&self, matrix: Mat4, rect: emath::Rect) -> Overlay {
        let mut result = Overlay::default();
        if self.robot_ui.drawing.is_some() {
            return result;
        }
        let Some(bundle) = self.sim_config.bundle() else {
            return result;
        };
        let Some(spec) = self.sim_config.preview_spec() else {
            return result;
        };
        let origin = bundle.effective_drivetrain_origin();
        let project =
            |v: Vec3| project_point(matrix, rect, scene::ground(v.x, v.y, v.z)).map(|(p, _)| p);
        let mut label = |v, text| {
            if let Some(p) = project(v).filter(|p| rect.contains(*p)) {
                result.labels.push((p, text));
            }
        };
        let mut line = |a, b| {
            if let (Some(a), Some(b)) = (project(a), project(b)) {
                result.lines.push((a, b));
            }
        };
        let cad = |p| Vec3::from(origin.point_to_drivetrain(p).map(|x| x as f32));
        let poses = spec.starting_poses().unwrap_or_default();
        let body = |id: &str| {
            if let Some(b) = self
                .sim_config
                .motion_frame()
                .and_then(|f| f.bodies.get(id))
            {
                return frame(b.position_m.map(f64::from), b.rotation_xyzw.map(f64::from));
            }
            if let Some(p) = poses.get(id) {
                return frame(p.translation.to_array(), p.rotation.to_array());
            }
            spec.bodies
                .iter()
                .find(|b| b.id == id)
                .map_or(Mat4::IDENTITY, |b| {
                    frame(b.initial_pos_local_m, b.initial_quat_xyzw)
                })
        };
        let local =
            |id: &str, p: [f64; 3]| body(id).transform_point3(Vec3::from(p.map(|x| x as f32)));
        let anchor = |id: &str| {
            spec.cad
                .iter()
                .flat_map(|cad| &cad.connectors)
                .find(|c| c.id == id)
                .map(|c| local(&c.body_id, c.position_body_m))
        };
        let placed = |occurrence: &[String], position| {
            let point = cad(position);
            if poses.is_empty() {
                return point;
            }
            let Some(source) = bundle
                .constraints
                .bodies
                .iter()
                .find(|b| b.occurrences.iter().any(|path| path == occurrence))
            else {
                return point;
            };
            let Some(rest) = spec.bodies.iter().find(|b| b.id == source.id) else {
                return point;
            };
            let reference = frame(rest.initial_pos_local_m, rest.initial_quat_xyzw);
            (body(&source.id) * reference.inverse()).transform_point3(point)
        };
        match self.robot_ui.section {
            RobotSection::Devices if self.sim_config.editing_drivetrain() => {
                for (i, w) in bundle.constraints.wheels.iter().enumerate() {
                    if !self.sim_config.drivetrain_wheels().map_or_else(
                        || bundle.drive_wheels().any(|x| x.occurrence == w.occurrence),
                        |wheels| wheels.contains(&w.occurrence),
                    ) {
                        continue;
                    }
                    let v = placed(&w.occurrence, w.center_onshape_m);
                    label(v, format!("{} {}", if v.x < 0. { "L" } else { "R" }, i + 1));
                    line(v, v - Vec3::Z * w.radius_m as f32);
                }
            }
            RobotSection::Devices => {
                for (id, path, pos) in bundle
                    .constraints
                    .motors
                    .iter()
                    .map(|m| (&m.id, &m.occurrence, m.position_onshape_m))
                    .chain(
                        bundle
                            .constraints
                            .sensors
                            .iter()
                            .map(|s| (&s.id, &s.occurrence, s.position_onshape_m)),
                    )
                {
                    let port = bundle
                        .hardware
                        .components
                        .get(id)
                        .and_then(|c| c.smart_port);
                    let at = spec
                        .sensors
                        .iter()
                        .find(|s| s.id == *id)
                        .map_or_else(|| placed(path, pos), |s| local(&s.body_id, s.mount_m));
                    label(at, port.map_or_else(|| "—".into(), |p| format!("P{p}")));
                }
                for s in &spec.sensors {
                    if !bundle.constraints.sensors.iter().any(|x| x.id == s.id) {
                        label(local(&s.body_id, s.mount_m), format!("P{}", s.port));
                    }
                }
            }
            RobotSection::Pose => {
                for (i, j) in spec.joints.iter().enumerate() {
                    let v = local(&j.parent_body, j.parent_anchor_m);
                    let ozton_robot_model::JointKind::Revolute { axis, .. } = j.kind;
                    let axis = body(&j.parent_body)
                        .transform_vector3(Vec3::from(axis.map(|x| x as f32)))
                        * 0.03;
                    if Some(j.id.as_str()) == self.sim_config.selected_joint() {
                        line(v - axis, v + axis);
                        label(v + axis, format!("Joint {}", i + 1));
                    } else {
                        line(v - axis * 0.2, v + axis * 0.2);
                    }
                }
            }
            RobotSection::Model if !self.robot_ui.hide_colliders => {
                for b in &spec.bodies {
                    if self
                        .robot_ui
                        .collider_body
                        .as_ref()
                        .is_some_and(|id| *id != b.id)
                    {
                        continue;
                    }
                    let parent = body(&b.id);
                    for c in &b.colliders {
                        let transform = parent * frame(c.local_pos_m, c.local_quat_xyzw);
                        outline(&c.shape, |a, b| {
                            line(transform.transform_point3(a), transform.transform_point3(b))
                        });
                    }
                }
            }
            RobotSection::Chassis | RobotSection::Inspection => {
                let extent = spec.cad.as_ref().map(|_| {
                    (
                        bundle.constraints.cad_bounds_min_onshape_m,
                        bundle.constraints.cad_bounds_max_onshape_m,
                    )
                });
                if let Some((lo, hi)) = extent {
                    let half =
                        (Vec3::from(hi.map(|v| v as f32)) - Vec3::from(lo.map(|v| v as f32))) * 0.5;
                    let center = (cad(lo) + cad(hi)) * 0.5;
                    let q = Quat::from_rotation_z(-origin.yaw_in_onshape_rad as f32);
                    box_edges(-half, half, |a, b| line(center + q * a, center + q * b));
                }
            }
            _ => {}
        }
        if matches!(
            self.robot_ui.section,
            RobotSection::Parts | RobotSection::Pose
        ) {
            let mut guide =
                |slide: &ozton_robot_model::components::mechanical::cable::LinearSlide| {
                    if let (Some(a), Some(b)) = (anchor(&slide.lower), anchor(&slide.upper)) {
                        line(a, b);
                    }
                };
            if self.robot_ui.section == RobotSection::Parts && self.sim_config.editing_route() {
                if let Some(slide) = self.sim_config.draft_slide() {
                    guide(slide);
                }
            } else if self.robot_ui.adding.is_none() {
                spec.components.slides.values().for_each(guide);
            }
        }
        result
    }
}

fn box_edges(lo: Vec3, hi: Vec3, mut line: impl FnMut(Vec3, Vec3)) {
    let point = |i: usize| {
        Vec3::from_array(std::array::from_fn(|axis| {
            if i & (1 << axis) == 0 {
                lo[axis]
            } else {
                hi[axis]
            }
        }))
    };
    for i in 0..8 {
        for bit in [1, 2, 4] {
            if i & bit == 0 {
                line(point(i), point(i | bit));
            }
        }
    }
}
fn outline(shape: &ColliderShape, mut line: impl FnMut(Vec3, Vec3)) {
    let v = |p: [f64; 3]| Vec3::from(p.map(|x| x as f32));
    match shape {
        ColliderShape::Box { half_extents_m: h } => box_edges(-v(*h), v(*h), line),
        ColliderShape::ConvexPoints { points_m } => {
            let (lo, hi) = points_m.iter().fold(
                (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
                |(lo, hi), p| (lo.min(v(*p)), hi.max(v(*p))),
            );
            box_edges(lo, hi, line);
        }
        ColliderShape::Cylinder {
            radius_m,
            half_height_m,
        } => {
            let h = Vec3::Z * *half_height_m as f32;
            for i in 0..16 {
                let at = |k: f32| {
                    let (s, c) = (k * std::f32::consts::TAU / 16.).sin_cos();
                    Vec3::new(c, s, 0.) * *radius_m as f32
                };
                let a = at(i as f32);
                let b = at((i + 1) as f32);
                line(a - h, b - h);
                line(a + h, b + h);
                if i % 4 == 0 {
                    line(a - h, a + h);
                }
            }
        }
        ColliderShape::Sphere { radius_m } => {
            let r = Vec3::splat(*radius_m as f32);
            box_edges(-r, r, line);
        }
    }
}
