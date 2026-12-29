//! Lay out rigid printed tag36h11 markers on upward-facing chassis geometry.
mod geometry;

use std::collections::BTreeSet;

use geometry::{Bounds, Part, Surface, Triangle};
use glam::{DVec2, DVec3};
use ozton_analysis::project::RobotTag;
use ozton_robot_model::RobotCadBundle;

pub(crate) const IDS: std::ops::RangeInclusive<u32> = 200..=255;
pub(crate) const DEFAULT_SIZE_M: f64 = 0.0635;
pub(crate) const SIZES_M: std::ops::RangeInclusive<f64> =
    f32::MIN_POSITIVE as f64..=f32::MAX as f64;
// The printed marker has a one-cell quiet zone around the eight-cell black square.
const BORDER: f64 = 10. / 8.;
const PLANE: f64 = 0.0001;

impl super::RobotModel {
    pub(crate) fn fit_tags(
        &self,
        bundle: &RobotCadBundle,
        face: Option<(&[String], f64)>,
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
        let fixed: BTreeSet<_> = bundle
            .constraints
            .bodies
            .iter()
            .filter(|body| body.is_chassis)
            .flat_map(|body| body.occurrences.iter().map(Vec::as_slice))
            .collect();
        if face.is_some_and(|(path, _)| !fixed.contains(path)) {
            return Err("Tracking tags must be fixed to the chassis.".into());
        }

        let mut parts = Vec::new();
        let mut surfaces = Vec::new();
        for instance in &self.assembly.instances {
            let Some(mesh) = &self.assembly.meshes[instance.mesh] else {
                continue;
            };
            let transform = (self.rebase * instance.transform).as_dmat4();
            let triangles: Vec<_> = mesh
                .gpu
                .source_triangles()
                .map(|t| t.map(|p| transform.transform_point3(DVec3::from_array(p))))
                .filter_map(Triangle::new)
                .collect();
            let is_fixed = fixed.contains(instance.path.as_slice());
            if let Some(part) = Part::new(triangles, is_fixed) {
                if face.is_none_or(|(path, _)| instance.path == path) {
                    surfaces.extend(part.mounts(face.map(|(_, height)| height)));
                }
                parts.push(part);
            }
        }

        if surfaces.is_empty() {
            return Err(if face.is_some() {
                "Choose an upward-facing, flat surface on a chassis-fixed part."
            } else {
                "No upward-facing, flat surfaces on chassis-fixed parts were found."
            }
            .into());
        }
        // Prefer larger mounting patches for tape contact. At equal area,
        // try the higher surface first for an overhead camera.
        surfaces.sort_by(|a, b| {
            b.area
                .total_cmp(&a.area)
                .then_with(|| b.height.total_cmp(&a.height))
        });
        layout(&surfaces, &parts, size, existing, &ids)
    }
}

fn layout(
    surfaces: &[Surface],
    parts: &[Part],
    size: f64,
    existing: &[RobotTag],
    ids: &[u32],
) -> Result<Vec<RobotTag>, String> {
    let side = size * BORDER;
    let mut added = Vec::with_capacity(ids.len());
    for surface in surfaces {
        // Even very small prints only need enough grid points to find the requested
        // count. Triangle barycentres also cover thin or disconnected mounting areas.
        let candidates = surface.candidates(side, ids.len());
        for center in candidates {
            let footprint = Bounds::square(center, side / 2.);
            if existing.iter().chain(&added).any(|tag| {
                let (s, c) = tag.top_yaw_rad.sin_cos();
                let other = Bounds::square(
                    DVec2::new(tag.right_m, tag.forward_m),
                    BORDER * tag.size_m * (s.abs() + c.abs()) / 2.,
                );
                center == DVec2::new(tag.right_m, tag.forward_m) || footprint.overlaps(other)
            }) || !surface.supports(center)
                || parts
                    .iter()
                    .any(|part| part.blocks(footprint, surface.height))
            {
                continue;
            }
            added.push(RobotTag {
                id: ids[added.len()],
                size_m: size,
                height_m: surface.height,
                right_m: center.x,
                forward_m: center.y,
                top_yaw_rad: 0.,
            });
            if added.len() == ids.len() {
                return Ok(added);
            }
        }
    }
    Err(format!(
        "Found {} clear placements for {} AprilTags at this print size.",
        added.len(),
        ids.len()
    ))
}

#[cfg(test)]
mod tests;
