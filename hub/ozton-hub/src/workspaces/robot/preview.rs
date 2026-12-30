//! 3D-to-2D viewport projection helpers for the interactive Robot setup stage.
use std::path::Path;

use glam::{Mat4, Vec3};

use crate::{project, scene, workspaces::robot::sim_config::connector_drivetrain_pos, App};

pub(crate) struct ConnectorPin {
    pub(crate) id: String,
    pub(crate) display_name: String,
    pub(crate) ozton_type: Option<String>,
    pub(crate) owner: String,
    pub(crate) body_id: String,
    pub(crate) position: emath::Pos2,
    pub(crate) depth: f32,
}

pub(crate) struct ProjectedTag {
    pub(crate) index: usize,
    pub(crate) id: u32,
    pub(crate) outer: [emath::Pos2; 4],
    pub(crate) black: [emath::Pos2; 4],
    pub(crate) white_cells: Vec<[emath::Pos2; 4]>,
    pub(crate) center: emath::Pos2,
    pub(crate) top_tip: emath::Pos2,
    pub(crate) selected: bool,
}

pub(crate) fn project_point(
    matrix: Mat4,
    rect: emath::Rect,
    point: Vec3,
) -> Option<(emath::Pos2, f32)> {
    let clip = matrix * point.extend(1.0);
    if !clip.is_finite() || clip.w <= 0.0 || clip.z.abs() > clip.w {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    Some((
        emath::pos2(
            rect.center().x + ndc.x * rect.width() * 0.5,
            rect.center().y - ndc.y * rect.height() * 0.5,
        ),
        ndc.z,
    ))
}

impl App {
    pub(crate) fn prepare_preview(&mut self) {
        let root = self
            .manifest
            .as_deref()
            .and_then(Path::parent)
            .unwrap_or(Path::new("."));
        let project = self.project.as_ref();
        let draft = self.description.draft();
        let draft_project = project.zip(draft).and_then(|(project, robot)| {
            let mut project = project.clone();
            project::apply_description(&mut project, robot).ok()?;
            Some(project)
        });
        let (spec, revision) = self.sim_config.robot_spec(root);
        self.geometry_cache.prepare(
            &mut self.preview_geometry,
            root,
            draft_project.as_ref().or(project),
            spec,
            revision,
            false,
            None,
            &mut self.feedback,
        );
    }

    pub(crate) fn connector_overlays(&self, matrix: Mat4, rect: emath::Rect) -> Vec<ConnectorPin> {
        let Some(bundle) = self.sim_config.bundle() else {
            return vec![];
        };
        let has_ozton = bundle.has_ozton_connectors();
        let show_all = self.robot_ui.show_all_cad_connectors;
        let used_by_band: std::collections::HashSet<&str> = bundle
            .overrides
            .components
            .rubber_bands
            .values()
            .flat_map(|b| b.anchors.iter().map(String::as_str))
            .collect();
        let poses = self
            .sim_config
            .preview_spec()
            .and_then(|spec| spec.starting_poses().ok())
            .unwrap_or_default();
        let string_spec = self
            .sim_config
            .preview_spec()
            .filter(|_| !poses.is_empty() && self.robot_ui.adding == Some(super::Addition::String));
        let mut pins = Vec::new();
        for conn in super::sim_config::mate_connectors(&bundle.constraints.connectors) {
            if self.robot_ui.drawing.is_some() && !self.robot_ui.connectors.contains(&conn.id) {
                continue;
            }
            // A drum mate can be exported on its stationary mount. Resolve
            // the same material point used when installing the string.
            let support = string_spec.and_then(|spec| {
                ozton_robot_model::components::mechanical::cable::route::support(spec, conn)
            });
            let (owner, point) =
                support.map_or((conn.body_id.as_str(), conn.position_body_m.into()), |p| {
                    (
                        p.body_id,
                        p.to_body.transform_point(conn.position_body_m.into()),
                    )
                });
            let pos_3d = poses.get(owner).map_or_else(
                || connector_drivetrain_pos(bundle, conn),
                |p| p.transform_point(point).to_array(),
            );
            let pt = scene::ground(pos_3d[0] as f32, pos_3d[1] as f32, pos_3d[2] as f32);
            if let Some((position, depth)) = project_point(matrix, rect, pt) {
                let tag = conn.ozton_tag();
                let visible = !has_ozton
                    || show_all
                    || tag.is_some()
                    || used_by_band.contains(conn.id.as_str());
                if visible && rect.contains(position) {
                    pins.push(ConnectorPin {
                        id: conn.id.clone(),
                        display_name: conn.display_name(),
                        ozton_type: tag.map(|t| t.kind.short_label().to_owned()),
                        owner: conn.owner.clone(),
                        body_id: owner.to_string(),
                        position,
                        depth,
                    });
                }
            }
        }
        pins.sort_by(|a, b| b.depth.total_cmp(&a.depth));

        pins
    }

    /// Projected robot-mounted AprilTag fiducial tiles with TOP orientation arrows.
    pub(crate) fn projected_tags(&self, matrix: Mat4, rect: emath::Rect) -> Vec<ProjectedTag> {
        let Some(project) = &self.project else {
            return vec![];
        };
        let tags = project.all_robot_tags();
        let active = self.robot_ui.selection.as_ref();
        let mut out = Vec::new();
        for (index, tag) in tags.into_iter().enumerate() {
            if tag.validate().is_err() {
                continue;
            }
            let (right, top) = tag.axes();
            let field = &ozton_scene::field_map::field_map().apriltag;
            let code = ozton_scene::field_map::ROBOT_TAG_CODES
                [(tag.id - u32::from(field.robot_id_range[0])) as usize];
            let half = tag.size_m as f32 * 0.5;
            let pitch = tag.size_m as f32 / f32::from(field.width_at_border);
            let center_3d = scene::ground(
                tag.right_m as f32,
                tag.forward_m as f32,
                tag.height_m as f32,
            );
            let [r, f, u] = top.map(|v| v as f32);
            let top_dir = scene::ground(r, f, u);
            let [r, f, u] = right.map(|v| v as f32);
            let right_dir = scene::ground(r, f, u);
            let proj = |pt| project_point(matrix, rect, pt).map(|(p, _)| p);
            let Some(center) = proj(center_3d) else {
                continue;
            };
            let Some(top_tip) = proj(center_3d + top_dir * (half * 1.45)) else {
                continue;
            };
            let point_at = |x, y| proj(center_3d + right_dir * x - top_dir * y);
            let square = |x, y, width| {
                Some([
                    point_at(x, y)?,
                    point_at(x + width, y)?,
                    point_at(x + width, y + width)?,
                    point_at(x, y + width)?,
                ])
            };
            let print_half = pitch * f32::from(field.total_width) * 0.5;
            let (Some(outer), Some(black)) = (
                square(-print_half, -print_half, 2. * print_half),
                square(-half, -half, 2. * half),
            ) else {
                continue;
            };
            // Screen coordinates point down. Front-facing prints wind clockwise.
            let [a, b, c, _] = outer;
            if (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) <= 0. {
                continue;
            }
            let white_cells = field
                .bit_cells
                .iter()
                .enumerate()
                .filter(|(bit, _)| code & (1 << (field.bit_cells.len() - 1 - bit)) != 0)
                .filter_map(|(_, &[x, y])| {
                    square(
                        f32::from(x) * pitch - half,
                        f32::from(y) * pitch - half,
                        pitch,
                    )
                })
                .collect();
            out.push(ProjectedTag {
                index,
                id: tag.id,
                outer,
                black,
                white_cells,
                center,
                top_tip,
                selected: active == Some(&super::RobotSelection::AprilTag(index)),
            });
        }
        out
    }
}

/// Keep stacked connectors clickable. Leader lines preserve their true projections.
pub(super) fn separate_pins(
    pins: &mut [ConnectorPin],
    rect: emath::Rect,
    lines: &mut Vec<(emath::Pos2, emath::Pos2)>,
) {
    const PITCH: f32 = 18.;
    let mut placed = Vec::<emath::Pos2>::new();
    for pin in pins.iter_mut().rev() {
        let origin = pin.position;
        let free = |p: emath::Pos2| {
            rect.shrink(7.).contains(p)
                && placed
                    .iter()
                    .all(|q| (p.x - q.x).abs() >= PITCH || (p.y - q.y).abs() >= PITCH)
        };
        if !free(origin) {
            let offsets = [
                emath::vec2(1., 0.),
                emath::vec2(-1., 0.),
                emath::vec2(0., 1.),
                emath::vec2(0., -1.),
            ];
            if let Some(target) = (1..=placed.len() + 1)
                .flat_map(|i| offsets.map(|d| origin + d * (PITCH * i as f32)))
                .find(|&p| free(p))
            {
                lines.push((origin, target));
                pin.position = target;
            }
        }
        placed.push(pin.position);
    }
}
