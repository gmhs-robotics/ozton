//! Edit an ordered route without committing partially selected connectors.
use ozton_robot_model::{
    components::mechanical::cable::{Cable, LinearSlide},
    CadConnector, RobotCadBundle, SimRobotSpec,
};

use crate::Form;

mod controls;

impl Draft {
    fn edit(
        &mut self,
        ui: &mut Form,
        bundle: &RobotCadBundle,
        spec: Option<&SimRobotSpec>,
        query: &mut String,
    ) -> Result<(), crate::HubError> {
        let spec = spec.ok_or("Resolve the other robot model errors before editing routes.")?;
        let cad = &bundle.constraints;
        match self {
            Self::Cable(_, line) => {
                controls::route(ui, cad, line, query);
                if line.selected_only {
                    use ozton_robot_model::components::mechanical::cable::route::{
                        connector, support,
                    };
                    let round = |id: &str| {
                        connector(spec, id)
                            .ok()
                            .and_then(|c| support(spec, c))
                            .is_some()
                    };
                    line.surface_start = round(&line.start);
                    line.surface_end = round(&line.end);
                }
                ui.separator();
                let geometry =
                    ozton_robot_model::components::mechanical::cable::CablePath::new(line, spec)?;
                let path = geometry.length_m()?;
                for (label, turns) in ["Start", "End"].into_iter().zip(geometry.turns()) {
                    if turns > 0. {
                        ui.monospace(format!("{label} wrap · {turns:.2} turns"));
                    }
                }
                ui.row(|ui| {
                    ui.monospace(format!("Path {:.2} mm", path * 1000.0));
                    if ui.button("Fit to path") {
                        line.length_m = path;
                    }
                });
                controls::millimeters(ui, "Unstretched length", &mut line.length_m);
                line.validate(spec)?;
                let slack = (line.length_m - path) * 1000.0;
                if (slack * 100.).round() == 0. {
                    ui.weak("Taut at the initial pose");
                } else {
                    let label = if slack > 0.0 { "slack" } else { "stretch" };
                    ui.weak(format!("{:.2} mm {label} at the initial pose", slack.abs()));
                }
                Ok(())
            }
            Self::Slide(_, slide) => {
                ui.weak("Pick two travel stops on one support, then a pin on the moving stage.");
                pick(ui, &cad.connectors, "Lower stop", &mut slide.lower);
                pick(ui, &cad.connectors, "Upper stop", &mut slide.upper);
                pick(ui, &cad.connectors, "Carriage", &mut slide.carriage);
                Ok(slide.validate(spec)?)
            }
        }
    }

    fn commit(self, bundle: &mut RobotCadBundle, delete: bool) {
        let profiles = &mut bundle.overrides.components;
        match self {
            Self::Cable(id, line) => {
                if delete {
                    profiles.cables.remove(&id);
                } else {
                    profiles.cables.insert(id, line);
                }
            }
            Self::Slide(id, slide) => {
                if delete {
                    profiles.start_slides_m.remove(&id);
                    profiles.slides.remove(&id);
                } else {
                    if let Some(c) = bundle
                        .constraints
                        .connectors
                        .iter()
                        .find(|c| c.id == slide.carriage)
                    {
                        profiles.start_free_bodies.remove(&c.body_id);
                    }
                    profiles.start_slides_m.remove(&id);
                    profiles.slides.insert(id, slide);
                }
            }
        }
    }
}

mod workflow;

#[derive(Default)]
pub(super) struct Editor {
    draft: Option<Draft>,
    query: String,
    repair_spec: Option<SimRobotSpec>,
}

enum Draft {
    Cable(String, Cable),
    Slide(String, LinearSlide),
}

impl Editor {
    pub(super) fn show(
        &mut self,
        ui: &mut Form,
        bundle: &mut RobotCadBundle,
        spec: Option<&SimRobotSpec>,
        interaction: &mut crate::workspaces::robot::RobotInteraction,
    ) -> bool {
        ui.stack(|ui| {
            let Some(draft) = &self.draft else {
                return false;
            };
            if spec.is_none() && self.repair_spec.is_none() {
                let mut geometry = bundle.clone();
                geometry.overrides.components.cables.clear();
                geometry.overrides.components.slides.clear();
                self.repair_spec = geometry.compile().ok();
            }
            let profiles = &bundle.overrides.components;
            let (id, exists) = match draft {
                Draft::Cable(id, _) => (id, profiles.cables.contains_key(id)),
                Draft::Slide(id, _) => (id, profiles.slides.contains_key(id)),
            };
            ui.heading(id);
            self.redraw(ui, interaction, spec);
            let id = id.clone();
            let draft = self.draft.as_mut().unwrap();
            interaction.context.controls(ui);
            ui.separator();
            let validation = ui.scope(id, |ui| {
                draft.edit(
                    ui,
                    bundle,
                    spec.or(self.repair_spec.as_ref()),
                    &mut self.query,
                )
            });
            if let Err(error) = &validation {
                ui.colored_label(ui.p.yellow, error);
            }
            let (apply, cancel, delete) = ui.row(|ui| {
                (
                    ui.enabled(validation.is_ok(), |ui| ui.primary("Apply")),
                    ui.button("Cancel"),
                    exists && ui.destructive("Delete"),
                )
            });
            if apply || delete || cancel {
                let draft = std::mem::take(self).draft.unwrap();
                if !cancel {
                    draft.commit(bundle, delete);
                    return true;
                }
            }
            false
        })
    }

    pub(super) fn begin_guide(&mut self, bundle: &RobotCadBundle, points: &[String]) {
        let p = &bundle.overrides.components;
        self.draft = Some({
            let id = (1..)
                .map(|i| format!("Guide {i}"))
                .find(|id| !p.slides.contains_key(id))
                .unwrap();
            Draft::Slide(
                id,
                LinearSlide {
                    lower: points[0].clone(),
                    upper: points[1].clone(),
                    carriage: points[2].clone(),
                },
            )
        });
    }
}

fn pick(ui: &mut Form, points: &[CadConnector], label: &str, id: &mut String) {
    let current = points.iter().find(|c| c.id == *id).map_or_else(
        || {
            if id.is_empty() {
                "Choose connector".into()
            } else {
                format!("Missing · {id}")
            }
        },
        |c| format!("{} · {}", c.name, c.owner),
    );
    ui.scope(label, |ui| {
        ui.menu(format!("{label} · {current}"), |ui| {
            for c in super::mate_connectors(points) {
                ui.choice(id, c.id.clone(), format!("{} · {}", c.name, c.owner));
            }
        })
    });
}

#[cfg(test)]
mod tests {
    use super::{workflow::reroute, Cable};
    use crate::workspaces::robot::sim_config::SimConfigPanel;
    #[test]
    fn redraw_keeps_the_cut_length_but_replaces_the_route() {
        let old = Cable {
            length_m: 0.28,
            start: "A".into(),
            ..Default::default()
        };
        let new = Cable {
            start: "B".into(),
            length_m: 0.4,
            ..Default::default()
        };
        let result = reroute(&old, new);
        assert_eq!(result.start, "B");
        assert_eq!(result.length_m, old.length_m);
    }

    #[test]
    fn replacing_and_cancelling_do_not_duplicate_or_mutate_saved_strings() {
        use ozton_robot_model::{CadConnector, RobotCadBundle};
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/robot.ozton");
        let mut bundle = RobotCadBundle::load_file(&path, None).unwrap();
        for (name, x) in [("A", 0.), ("B", 0.2), ("C", 0.3)] {
            bundle.constraints.connectors.push(CadConnector {
                id: name.into(),
                name: name.into(),
                owner: "frame".into(),
                body_id: "chassis".into(),
                position_body_m: [x, 0., 0.5],
            });
        }
        let old = Cable {
            selected_only: true,
            start: "A".into(),
            end: "B".into(),
            length_m: 0.2,
            ..Default::default()
        };
        bundle
            .overrides
            .components
            .cables
            .insert("Lift".into(), old.clone());
        let mut panel = SimConfigPanel::default();
        panel.set_bundle(bundle);
        let new = Cable {
            end: "C".into(),
            length_m: 0.3,
            ..old.clone()
        };
        for apply in [false, true] {
            panel.edit_string("Lift");
            assert!(!panel.has_changes());
            panel.finish_string(new.clone(), true).unwrap();
            assert!(panel.has_changes());
            assert_eq!(panel.draft_string().unwrap().0, "Lift");
            assert_eq!(
                panel.bundle().unwrap().overrides.components.cables["Lift"],
                old
            );
            if apply {
                panel
                    .cable_editor
                    .draft
                    .take()
                    .unwrap()
                    .commit(panel.bundle.as_mut().unwrap(), false);
            } else {
                panel.close_route();
                assert!(!panel.has_changes());
            }
        }
        let spec = panel.bundle().unwrap().compile().unwrap();
        assert_eq!(spec.components.cables.len(), 1);
        assert_eq!(spec.components.cables["Lift"].end, "C");
        assert_eq!(spec.components.cables["Lift"].length_m, 0.2);
    }
}
