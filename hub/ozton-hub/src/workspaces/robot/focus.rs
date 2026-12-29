//! A workflow names its relevant geometry. Visibility never changes the CAD model.
use glam::{Mat4, Vec3};

use super::{Addition, RobotSection, RobotSelection};
use crate::{App, Form};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) enum ContextStyle {
    Show,
    #[default]
    Dim,
    Hide,
}

impl ContextStyle {
    pub(super) fn controls(&mut self, ui: &mut Form) {
        ui.weak("Other parts");
        ui.segmented(|ui| {
            ui.seg(self, Self::Show, "Show");
            ui.seg(self, Self::Dim, "Dim");
            ui.seg(self, Self::Hide, "Hide");
        });
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Frame {
    pub center: Vec3,
    pub normal: Vec3,
    pub radius: f32,
}

impl Frame {
    // Use the displayed matrix, including optical zoom and any user orbit.
    pub(super) fn unproject(
        self,
        matrix: Mat4,
        rect: emath::Rect,
        at: emath::Pos2,
    ) -> Option<Vec3> {
        let delta = at - rect.center();
        let inv = matrix.inverse();
        let [a, b] = [-1., 1.].map(|z| {
            inv.project_point3(Vec3::new(
                2. * delta.x / rect.width(),
                -2. * delta.y / rect.height(),
                z,
            ))
        });
        let ray = b - a;
        let denom = ray.dot(self.normal);
        // An edge-on plane has no reliable pointer intersection.
        if denom.abs() < ray.length() * 0.05 {
            return None;
        }
        let t = (self.center - a).dot(self.normal) / denom;
        (0.0..=1.0).contains(&t).then_some(a + ray * t)
    }
}

#[derive(Default, Clone, PartialEq)]
pub(crate) struct Focus {
    pub style: ContextStyle,
    pub frame: Option<Frame>,
    paths: std::collections::BTreeSet<Vec<String>>,
    band: Option<(String, bool)>,
}

impl Focus {
    pub fn relevant(&self, path: &[String]) -> bool {
        self.paths.contains(path)
    }
    pub fn shows_band(&self, id: &str, legacy: bool) -> bool {
        self.style == ContextStyle::Show
            || self
                .band
                .as_ref()
                .is_some_and(|(name, old)| name == id && *old == legacy)
    }
}

impl App {
    pub(crate) fn robot_focus(&self) -> Option<Focus> {
        let state = &self.robot_ui;
        let bundle = self.sim_config.bundle()?;
        let mut focus = Focus {
            style: state.context,
            ..Focus::default()
        };
        let mut include = |id: &str| {
            if let Some(path) = self
                .preview_geometry
                .robot()
                .zip(self.sim_config.preview_spec())
                .and_then(|(model, spec)| model.mount_paths(spec).get(id))
            {
                focus.paths.insert(path.clone());
            }
        };
        if let Some(drawing) = &state.drawing {
            focus.frame = Some(drawing.frame);
            for id in &state.connectors {
                include(id);
            }
            focus
                .paths
                .extend(drawing.occurrences().into_iter().map(<[String]>::to_vec));
        } else if matches!(
            state.adding,
            Some(Addition::String | Addition::Guide | Addition::Band)
        ) {
            let all = state.show_all_cad_connectors || !bundle.has_ozton_connectors();
            for c in super::sim_config::mate_connectors(&bundle.constraints.connectors) {
                if all || c.ozton_tag().is_some() || state.connectors.contains(&c.id) {
                    include(&c.id);
                }
            }
        } else if state.adding == Some(Addition::Roller) {
            for (path, _, kind) in self.preview_geometry.robot()?.cad_parts() {
                if super::object::kind_with_fallback(Some(bundle), path, kind) == "Sprocket" {
                    focus.paths.insert(path.to_vec());
                }
            }
        } else if state.section == RobotSection::Parts && self.sim_config.editing_route() {
            for id in self.sim_config.route_nodes() {
                include(id);
            }
        } else {
            if !matches!(state.section, RobotSection::Part | RobotSection::Object) {
                return None;
            }
            match state.selection.as_ref()? {
                RobotSelection::RubberBand(id) => {
                    let band = self.sim_config.selected_band(id)?;
                    for anchor in &band.anchors {
                        include(anchor);
                    }
                    if let Some(route) = &band.route {
                        for c in &bundle.constraints.connectors {
                            if route.uses_connector(&c.id) {
                                include(&c.id);
                            }
                        }
                    }
                    focus.band = Some((id.clone(), false));
                }
                RobotSelection::RubberBandNet(id) => {
                    let net = bundle.overrides.components.rubber_band_nets.get(id)?;
                    for guide in &net.sprockets {
                        for anchor in &guide.grooves {
                            include(anchor);
                        }
                    }
                    focus.band = Some((id.clone(), true));
                }
                RobotSelection::Roller(_) => {
                    focus.paths = self
                        .selected_cad_occurrences()
                        .into_iter()
                        .map(<[String]>::to_vec)
                        .collect();
                }
                _ => return None,
            }
        }
        if focus.paths.is_empty() && focus.frame.is_none() && focus.band.is_none() {
            return None;
        }
        Some(focus)
    }
}

#[cfg(test)]
mod tests;
