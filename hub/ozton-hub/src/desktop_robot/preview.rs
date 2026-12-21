//! Screen-space controls for surveyed devices on the shared robot preview.
use std::path::Path;

use eframe::egui as eg;
use glam::{Mat4, Vec3};
use ozton_robot::Device;

use crate::{
    project,
    render3d::{self, Camera},
    scene, theme, App,
};

const MARKER_RADIUS: f32 = 11.0;

struct Marker {
    key: String,
    label: String,
    port: u8,
    position: eg::Pos2,
    direction: Option<eg::Vec2>,
    depth: f32,
    editing: bool,
}

pub(super) fn project_point(matrix: Mat4, rect: eg::Rect, point: Vec3) -> Option<(eg::Pos2, f32)> {
    let clip = matrix * point.extend(1.0);
    if !clip.is_finite() || clip.w <= 0.0 || clip.z.abs() > clip.w {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    Some((
        eg::pos2(
            rect.center().x + ndc.x * rect.width() * 0.5,
            rect.center().y - ndc.y * rect.height() * 0.5,
        ),
        ndc.z,
    ))
}

impl App {
    pub(crate) fn paint_robot_preview(&mut self, ui: &eg::Ui, view: &eg::Response, rect: eg::Rect) {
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
        let spec = spec.filter(|spec| {
            project
                .and_then(|project| project.cad.as_ref())
                .is_none_or(|visual| {
                    spec.cad.as_ref().is_some_and(|sim| {
                        root.join(&visual.path) == root.join(&sim.glb_path)
                            && visual.metres_per_unit == sim.metres_per_unit
                            && visual.rotation_xyzw == sim.rotation_xyzw
                            && visual.translation_right_forward_up_m == sim.translation_m
                    })
                })
        });
        self.geometry_cache.prepare(
            &mut self.preview_geometry,
            root,
            draft_project.as_ref().or(project),
            spec,
            revision,
            None,
            &mut self.feedback,
        );

        let mut cfg = self.preview_geometry.cfg.clone();
        if draft.is_some() {
            // The interactive overlay draws all surveyed device kinds.
            cfg.sensors.clear();
        }

        let bg = theme::Palette::from_ui(ui).deep;
        let mut camera = None;
        render3d::paint_viewport(ui, rect, bg, || {
            camera = self.preview.render_setup(
                rect,
                &cfg,
                self.preview_geometry.assets.as_deref(),
                self.preview_geometry.robot.as_deref(),
                self.preview_field,
            );
        });
        let Some(camera) = camera else { return };
        let matrix = camera.matrix();
        let tag = project
            .and_then(|project| project.robot_tag)
            .filter(|tag| tag.validate().is_ok());
        if let Some(tag) = tag {
            super::tag::paint(ui, rect, matrix, tag);
        }
        let Some(robot) = draft else { return };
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
        self.paint_device_markers(ui, view, rect, markers);
    }

    fn paint_device_markers(
        &mut self,
        ui: &eg::Ui,
        view: &eg::Response,
        rect: eg::Rect,
        mut markers: Vec<Marker>,
    ) {
        // Paint distant labels first so overlapping targets match the visible port.
        markers.sort_by(|a, b| b.depth.total_cmp(&a.depth));
        let hot = view
            .hover_pos()
            .or_else(|| view.interact_pointer_pos())
            .and_then(|pointer| {
                markers
                    .iter()
                    .enumerate()
                    .rev()
                    .filter_map(|(index, marker)| {
                        let distance = pointer.distance_sq(marker.position);
                        (distance <= MARKER_RADIUS.powi(2)).then_some((index, distance))
                    })
                    .min_by(|(_, a), (_, b)| a.total_cmp(b))
                    .map(|(index, _)| index)
            });
        let palette = theme::Palette::from_ui(ui);
        let painter = ui.painter().with_clip_rect(rect);
        for (index, marker) in markers.iter().enumerate() {
            let highlighted = hot == Some(index) || marker.editing;
            let border = if highlighted {
                palette.blue
            } else {
                palette.dim
            };
            if let Some(direction) = marker.direction {
                painter.line_segment(
                    [
                        marker.position,
                        marker.position + direction * (MARKER_RADIUS + 12.0),
                    ],
                    eg::Stroke::new(2.0_f32, border),
                );
            }
            painter.circle(
                marker.position,
                MARKER_RADIUS,
                palette.panel,
                eg::Stroke::new(2.0_f32, border),
            );
            painter.text(
                marker.position,
                eg::Align2::CENTER_CENTER,
                marker.port,
                eg::FontId::proportional(11.0),
                palette.text,
            );
        }
        if let Some(marker) = hot.map(|index| &markers[index]) {
            let can_edit = !self.deployment.busy() && !self.description.editing_device();
            let response = view
                .clone()
                .on_hover_text(format!("{} · Port {}", marker.label, marker.port));
            if can_edit {
                let response = response.on_hover_cursor(eg::CursorIcon::PointingHand);
                if response.clicked_by(eg::PointerButton::Primary) {
                    self.editor.section = 0;
                    self.description.select_device(&marker.key);
                }
            }
        }
    }
}
