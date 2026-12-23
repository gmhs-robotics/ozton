use glam::{Mat4, Vec3};
use ozton_robot::Device;

use crate::scene;
pub(crate) struct Marker {
    pub(crate) key: String,
    pub(crate) label: String,
    pub(crate) port: u8,
    pub(crate) position: emath::Pos2,
    pub(crate) direction: Option<emath::Vec2>,
    pub(crate) depth: f32,
    pub(crate) editing: bool,
}

pub(super) fn project_point(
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

use std::path::Path;

use crate::{project, App};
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

    pub(crate) fn markers(&self, matrix: Mat4, rect: emath::Rect) -> Vec<Marker> {
        let Some(robot) = self.description.draft() else {
            return vec![];
        };
        let origin = robot.geometry.tracking_origin;
        let edit = self.description.device_draft();
        let mut markers = Vec::new();
        let mut add = |key: &str, device: &Device, port, editing| {
            let Some(mount) = device.mount else { return };
            let [right, forward, up] = mount.rebased_xyz(origin).map(|value| value as f32);
            let start = scene::ground(right, forward, up);
            let Some((position, depth)) = project_point(matrix, rect, start) else {
                return;
            };
            if !rect.contains(position) {
                return;
            }
            let yaw = mount.yaw.degrees().to_radians() as f32;
            let direction = scene::ground(-yaw.sin(), yaw.cos(), 0.0);
            let direction = project_point(matrix, rect, start + direction * 0.10)
                .map(|(tip, _)| (tip - position).normalized());
            markers.push(Marker {
                key: key.to_owned(),
                label: device.display_label(key),
                port,
                position,
                direction,
                depth,
                editing,
            });
        };
        for (key, device) in &robot.devices {
            if !edit.is_some_and(|(editing_key, _, _)| editing_key == key) {
                add(key, device, device.port, false);
            }
        }
        if let Some((key, device, port)) = edit {
            add(key, device, port, true);
        }

        markers.sort_by(|a, b| b.depth.total_cmp(&a.depth));
        markers
    }
    pub(crate) fn tag_outline(
        &self,
        matrix: Mat4,
        rect: emath::Rect,
    ) -> Option<(u32, Vec<emath::Pos2>)> {
        let tag = self
            .project
            .as_ref()?
            .robot_tag
            .filter(|tag| tag.validate().is_ok())?;
        let yaw = tag.top_yaw_rad as f32;
        let (sin, cos) = yaw.sin_cos();
        let half = tag.size_m as f32 * 0.5;
        let center = crate::scene::ground(
            tag.right_m as f32,
            tag.forward_m as f32,
            tag.height_m as f32,
        );
        let top = crate::scene::ground(-sin * half, cos * half, 0.0);
        let right = crate::scene::ground(cos * half, sin * half, 0.0);
        let project = |point| project_point(matrix, rect, point).map(|(pos, _)| pos);
        let points: Option<Vec<_>> = [
            center + top - right,
            center + top + right,
            center - top + right,
            center - top - right,
        ]
        .into_iter()
        .map(project)
        .collect();
        Some((tag.id, points?))
    }
}
