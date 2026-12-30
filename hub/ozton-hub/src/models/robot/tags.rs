//! Fit rigid printed tag36h11 markers to exposed, chassis-fixed CAD surfaces.
mod envelope;
mod geometry;
mod layout;
mod motion;

use std::collections::BTreeMap;

use envelope::Envelope;
use geometry::{Bounds, Part, Surface, Triangle};
use glam::{DVec3, Vec3};
use layout::{fit_layouts, Layout};
use ozton_analysis::project::RobotTag;
use ozton_robot_model::SimRobotSpec;

pub(crate) const IDS: std::ops::RangeInclusive<u32> = 200..=255;
pub(crate) const DEFAULT_SIZE_M: f64 = 0.0635;
pub(crate) const SIZES_M: std::ops::RangeInclusive<f64> =
    f32::MIN_POSITIVE as f64..=f32::MAX as f64;
// The printed marker has a one-cell quiet zone around the eight-cell black square.
const BORDER: f64 = 10. / 8.;
const PLANE: f64 = 0.0001;

#[derive(Clone, Copy)]
enum Face {
    Top,
    Right,
    Left,
}

impl Face {
    fn project(self, p: DVec3) -> DVec3 {
        match self {
            Self::Top => p,
            Self::Right => DVec3::new(p.y, p.z, p.x),
            Self::Left => DVec3::new(-p.y, p.z, -p.x),
        }
    }

    fn unproject(self, p: DVec3) -> DVec3 {
        match self {
            Self::Top => p,
            Self::Right => DVec3::new(p.z, p.x, p.y),
            Self::Left => DVec3::new(-p.z, -p.x, p.y),
        }
    }

    fn tag(self, p: DVec3, id: u32, size_m: f64) -> RobotTag {
        let p = self.unproject(p);
        RobotTag {
            id,
            size_m,
            height_m: p.z,
            right_m: p.x,
            forward_m: p.y,
            top_yaw_rad: match self {
                Self::Top => 0.,
                Self::Right => std::f64::consts::FRAC_PI_2,
                Self::Left => -std::f64::consts::FRAC_PI_2,
            },
            side_mount: !matches!(self, Self::Top),
        }
    }
}

impl super::RobotModel {
    pub(crate) fn fit_tags(
        &self,
        spec: &SimRobotSpec,
        face: Option<(&[String], Vec3)>,
        count: usize,
        size: f64,
        existing: &[RobotTag],
    ) -> Result<Vec<RobotTag>, String> {
        if !SIZES_M.contains(&size) || count == 0 {
            return Err("Enter a positive tag count and a valid print size.".into());
        }
        let ids: Vec<_> = IDS
            .filter(|id| !existing.iter().any(|tag| tag.id == *id))
            .take(count)
            .collect();
        if ids.len() < count {
            return Err(format!(
                "Only {} unused robot tag IDs are available.",
                ids.len()
            ));
        }
        let bodies: BTreeMap<_, _> = spec
            .bodies
            .iter()
            .map(|body| {
                let rest = super::rigid_transform(
                    body.initial_pos_local_m.map(|v| v as f32),
                    body.initial_quat_xyzw.map(|v| v as f32),
                );
                (body.id.as_str(), (body, rest))
            })
            .collect();
        let motions = motion::Motions::new(spec);
        let mut sweeps = Vec::new();
        let mut layouts = [Face::Top, Face::Right, Face::Left].map(Layout::new);
        for (instance, binding) in self.assembly.instances.iter().zip(&self.bindings) {
            let Some(mesh) = &self.assembly.meshes[instance.mesh] else {
                continue;
            };
            let bound = binding.as_ref().and_then(|binding| {
                let (body, rest) = bodies.get(binding.body_id.as_str())?;
                Some((*body, *rest * binding.local_mesh))
            });
            let fixed = bound.is_some_and(|(body, _)| body.is_chassis);
            if !fixed && face.is_some_and(|(path, _)| path == instance.path) {
                return Err("Tracking tags must be fixed to the chassis.".into());
            }
            // Displayed instances can already be posed at a configured starting
            // position. Sweeps are defined relative to the original CAD pose.
            let transform = bound
                .map_or_else(
                    || self.rebase * instance.transform,
                    |(_, rest_transform)| rest_transform,
                )
                .as_dmat4();
            let triangles: Vec<_> = mesh
                .gpu
                .source_triangles()
                .map(|t| t.map(|p| transform.transform_point3(DVec3::from_array(p))))
                .collect();
            if let Some((body, _)) = bound.filter(|(body, _)| !body.is_chassis) {
                if let Some(bounds) = Envelope::of(triangles.iter().flatten().copied()) {
                    sweeps.push(motions.sweep(bounds, &body.id)?);
                }
                continue;
            }
            for layout in &mut layouts {
                let triangles = triangles
                    .iter()
                    .filter_map(|t| Triangle::new(t.map(|p| layout.face.project(p))))
                    .collect();
                if let Some(part) = Part::new(triangles, fixed) {
                    match face {
                        None => layout.surfaces.extend(part.mounts(None)),
                        Some((path, p)) if path == instance.path => {
                            let local = layout.face.project(DVec3::new(
                                p.x as f64,
                                -p.z as f64,
                                p.y as f64,
                            ));
                            layout.surfaces.extend(
                                part.mounts(Some(local.z))
                                    .into_iter()
                                    .filter(|surface| surface.supports(local.truncate())),
                            );
                        }
                        _ => {}
                    }
                    layout.parts.push(part);
                }
            }
        }
        if layouts.iter().all(|layout| layout.surfaces.is_empty()) {
            return Err("Choose a flat top or side surface fixed to the chassis.".into());
        }
        for layout in &mut layouts {
            layout.sort();
        }
        fit_layouts(&layouts, &sweeps, size, existing, &ids)
    }
}

#[cfg(test)]
mod tests;
