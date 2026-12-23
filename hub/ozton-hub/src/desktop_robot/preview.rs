//! 3D-to-2D viewport projection helpers for the interactive Robot setup stage.
use std::path::Path;

use glam::{Mat4, Vec3};
use ozton_robot::Device;
use ozton_sim_core::CadSensorKind;

use super::state::RobotSelection;
use crate::{
    desktop_sim_config::{compact_cad_label, connector_drivetrain_pos},
    project, scene, App,
};

pub(crate) struct Marker {
    pub(crate) key: String,
    pub(crate) label: String,
    pub(crate) port: u8,
    pub(crate) position: emath::Pos2,
    pub(crate) direction: Option<emath::Vec2>,
    pub(crate) depth: f32,
    pub(crate) editing: bool,
}

pub(crate) struct CadPin {
    pub(crate) id: String,
    pub(crate) label: String,
    pub(crate) kind_tag: &'static str,
    pub(crate) is_motor: bool,
    pub(crate) port: Option<u8>,
    pub(crate) position: emath::Pos2,
    pub(crate) direction: Option<emath::Vec2>,
    pub(crate) depth: f32,
    pub(crate) selected: bool,
}

pub(crate) struct ConnectorPin {
    pub(crate) id: String,
    pub(crate) name: String,
    pub(crate) display_name: String,
    pub(crate) ozton_type: Option<String>,
    pub(crate) owner: String,
    pub(crate) body_id: String,
    pub(crate) pos_3d: [f64; 3],
    pub(crate) position: emath::Pos2,
    pub(crate) depth: f32,
}

pub(crate) struct BandSegment {
    pub(crate) id: String,
    pub(crate) summary: String,
    pub(crate) a: emath::Pos2,
    pub(crate) b: emath::Pos2,
    pub(crate) distance_m: f64,
    pub(crate) rest_tension_n: f64,
    pub(crate) count: u16,
    pub(crate) selected: bool,
}

pub(crate) struct PolyPin {
    pub(crate) id: String,
    pub(crate) label: String,
    pub(crate) thickness_in: f64,
    pub(crate) legal: bool,
    pub(crate) finish_label: &'static str,
    pub(crate) position: emath::Pos2,
    pub(crate) selected: bool,
}

pub(crate) struct ProjectedTag {
    pub(crate) index: usize,
    pub(crate) id: u32,
    pub(crate) outer: [emath::Pos2; 4],
    pub(crate) inner: [emath::Pos2; 4],
    pub(crate) center: emath::Pos2,
    pub(crate) top_tip: emath::Pos2,
    pub(crate) selected: bool,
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

    /// Surveyed / `robot.yaml` device pins.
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

    /// Recognized Onshape CAD motors & sensors projected into the 3D robot viewport.
    pub(crate) fn cad_component_pins(&self, matrix: Mat4, rect: emath::Rect) -> Vec<CadPin> {
        let Some(bundle) = self.sim_config.bundle() else {
            return vec![];
        };
        let origin = bundle.effective_drivetrain_origin();
        let selected_id = match &self.robot_ui.selection {
            Some(RobotSelection::CadComponent(id)) => Some(id.as_str()),
            _ => None,
        };
        let mut pins = Vec::new();

        for motor in &bundle.constraints.motors {
            let p_drive = origin.point_to_drivetrain(motor.position_onshape_m);
            let start = scene::ground(p_drive[0] as f32, p_drive[1] as f32, p_drive[2] as f32);
            let Some((position, depth)) = project_point(matrix, rect, start) else {
                continue;
            };
            if !rect.contains(position) {
                continue;
            }
            let axis = origin.vector_to_drivetrain(motor.axis_onshape);
            let dir_3d = scene::ground(axis[0] as f32, axis[1] as f32, axis[2] as f32);
            let direction = project_point(matrix, rect, start + dir_3d.normalize_or_zero() * 0.08)
                .map(|(tip, _)| (tip - position).normalized());
            let port = bundle
                .hardware
                .components
                .get(&motor.id)
                .and_then(|c| c.smart_port);
            pins.push(CadPin {
                id: motor.id.clone(),
                label: compact_cad_label(&motor.name),
                kind_tag: if motor.is_5_5w { "5.5W" } else { "M" },
                is_motor: true,
                port,
                position,
                direction,
                depth,
                selected: selected_id == Some(motor.id.as_str()),
            });
        }

        for sensor in &bundle.constraints.sensors {
            let p_drive = origin.point_to_drivetrain(sensor.position_onshape_m);
            let start = scene::ground(p_drive[0] as f32, p_drive[1] as f32, p_drive[2] as f32);
            let Some((position, depth)) = project_point(matrix, rect, start) else {
                continue;
            };
            if !rect.contains(position) {
                continue;
            }
            let kind_tag = match sensor.kind {
                CadSensorKind::Imu => "IMU",
                CadSensorKind::Distance => "DST",
                CadSensorKind::Rotation => "ROT",
                CadSensorKind::Radio => "RAD",
            };
            let port = bundle
                .hardware
                .components
                .get(&sensor.id)
                .and_then(|c| c.smart_port);
            pins.push(CadPin {
                id: sensor.id.clone(),
                label: compact_cad_label(&sensor.name),
                kind_tag,
                is_motor: false,
                port,
                position,
                direction: None,
                depth,
                selected: selected_id == Some(sensor.id.as_str()),
            });
        }

        pins.sort_by(|a, b| b.depth.total_cmp(&a.depth));
        pins
    }

    /// Named Onshape mate connectors and existing rubber bands projected into the 3D viewport.
    pub(crate) fn connector_overlays(
        &self,
        matrix: Mat4,
        rect: emath::Rect,
    ) -> (Vec<ConnectorPin>, Vec<BandSegment>) {
        let Some(bundle) = self.sim_config.bundle() else {
            return (vec![], vec![]);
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
        let mut pins = Vec::new();
        let mut by_id = std::collections::HashMap::new();
        for conn in &bundle.constraints.connectors {
            let pos_3d = connector_drivetrain_pos(bundle, conn);
            let pt = scene::ground(pos_3d[0] as f32, pos_3d[1] as f32, pos_3d[2] as f32);
            if let Some((position, depth)) = project_point(matrix, rect, pt) {
                by_id.insert(conn.id.as_str(), (position, pos_3d));
                let tag = conn.ozton_tag();
                let visible = !has_ozton
                    || show_all
                    || tag.is_some()
                    || used_by_band.contains(conn.id.as_str());
                if visible && rect.contains(position) {
                    pins.push(ConnectorPin {
                        id: conn.id.clone(),
                        name: conn.name.clone(),
                        display_name: conn.display_name(),
                        ozton_type: tag.map(|t| t.kind.short_label().to_owned()),
                        owner: conn.owner.clone(),
                        body_id: conn.body_id.clone(),
                        pos_3d,
                        position,
                        depth,
                    });
                }
            }
        }
        pins.sort_by(|a, b| b.depth.total_cmp(&a.depth));

        let selected_band = match &self.robot_ui.selection {
            Some(RobotSelection::RubberBand(id)) => Some(id.as_str()),
            _ => None,
        };
        let mut bands = Vec::new();
        for (id, band) in &bundle.overrides.components.rubber_bands {
            if let (Some(&(a, pa)), Some(&(b, pb))) = (
                by_id.get(band.anchors[0].as_str()),
                by_id.get(band.anchors[1].as_str()),
            ) {
                let distance_m =
                    ((pa[0] - pb[0]).powi(2) + (pa[1] - pb[1]).powi(2) + (pa[2] - pb[2]).powi(2))
                        .sqrt();
                let rest_tension_n = band.tension_at(distance_m);
                let (summary, count) = match band.spec {
                    Some(spec) => (spec.summary(), spec.effective_count()),
                    None => ("Custom".to_owned(), 1),
                };
                bands.push(BandSegment {
                    id: id.clone(),
                    summary,
                    a,
                    b,
                    distance_m,
                    rest_tension_n,
                    count,
                    selected: selected_band == Some(id.as_str()),
                });
            }
        }
        (pins, bands)
    }

    /// Project the anchor point of a clicked 3D CAD part into viewport coordinates.
    pub(crate) fn projected_picked_part(
        &self,
        matrix: Mat4,
        rect: emath::Rect,
    ) -> Option<emath::Pos2> {
        let Some(RobotSelection::CadPart(part)) = &self.robot_ui.selection else {
            return None;
        };
        project_point(matrix, rect, part.anchor_3d).map(|(p, _)| p)
    }

    /// Projected labels for configured polycarbonate sheets in the 3D robot viewport.
    pub(crate) fn polycarbonate_pins(&self, matrix: Mat4, rect: emath::Rect) -> Vec<PolyPin> {
        let Some(bundle) = self.sim_config.bundle() else {
            return vec![];
        };
        let Some(model) = self.preview_geometry.robot() else {
            return vec![];
        };
        let selected_occ = self.selected_cad_occurrence();
        let mut pins = Vec::new();
        for (id, poly) in &bundle.overrides.components.polycarbonates {
            let Some(center) = model.occurrence_center_world(&poly.occurrence) else {
                continue;
            };
            let Some((position, _)) = project_point(matrix, rect, center) else {
                continue;
            };
            if !rect.contains(position) {
                continue;
            }
            let label = if poly.label.trim().is_empty() {
                id.clone()
            } else {
                poly.label.clone()
            };
            pins.push(PolyPin {
                id: id.clone(),
                label,
                thickness_in: poly.thickness_in(),
                legal: poly.is_vex_legal(),
                finish_label: poly.finish.label(),
                position,
                selected: selected_occ.as_deref() == Some(poly.occurrence.as_slice()),
            });
        }
        pins
    }

    /// Projected robot-mounted AprilTag fiducial tiles with TOP orientation arrows.
    pub(crate) fn projected_tags(&self, matrix: Mat4, rect: emath::Rect) -> Vec<ProjectedTag> {
        let Some(project) = &self.project else {
            return vec![];
        };
        let tags = project.all_robot_tags();
        let active_idx = self.robot_ui.active_tag_index;
        let mut out = Vec::new();
        for (index, tag) in tags.into_iter().enumerate() {
            if tag.validate().is_err() {
                continue;
            }
            let yaw = tag.top_yaw_rad as f32;
            let (sin, cos) = yaw.sin_cos();
            let half = tag.size_m as f32 * 0.5;
            let inner_half = half * 0.72;
            let center_3d = scene::ground(
                tag.right_m as f32,
                tag.forward_m as f32,
                tag.height_m as f32,
            );
            let top_dir = scene::ground(-sin, cos, 0.0);
            let right_dir = scene::ground(cos, sin, 0.0);
            let proj = |pt| project_point(matrix, rect, pt).map(|(p, _)| p);
            let Some(center) = proj(center_3d) else {
                continue;
            };
            let Some(top_tip) = proj(center_3d + top_dir * (half * 1.45)) else {
                continue;
            };
            let corners = |h: f32| -> Option<[emath::Pos2; 4]> {
                let t = top_dir * h;
                let r = right_dir * h;
                Some([
                    proj(center_3d + t - r)?,
                    proj(center_3d + t + r)?,
                    proj(center_3d - t + r)?,
                    proj(center_3d - t - r)?,
                ])
            };
            let (Some(outer), Some(inner)) = (corners(half), corners(inner_half)) else {
                continue;
            };
            out.push(ProjectedTag {
                index,
                id: tag.id,
                outer,
                inner,
                center,
                top_tip,
                selected: index == active_idx,
            });
        }
        out
    }
}
