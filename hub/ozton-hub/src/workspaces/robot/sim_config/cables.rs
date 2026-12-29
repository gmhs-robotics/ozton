//! Edit an ordered route without committing partially selected connectors.
use ozton_robot_model::{
    components::mechanical::cable::{Cable, LinearSlide},
    CadConnector, RobotCadBundle, SimRobotSpec,
};

use crate::Form;

mod controls;

#[derive(Default)]
pub(super) struct Editor {
    draft: Option<Draft>,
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
    ) -> bool {
        ui.stack(|ui| {
            if self.draft.is_none() {
                self.list(ui, bundle);
                // Allow stale connector references to be repaired after a CAD reimport.
                if self.draft.is_some() && spec.is_none() {
                    let mut geometry = bundle.clone();
                    geometry.overrides.components.cables.clear();
                    geometry.overrides.components.slides.clear();
                    self.repair_spec = geometry.compile().ok();
                }
                return false;
            }
            let draft = self.draft.as_mut().unwrap();
            let profiles = &bundle.overrides.components;
            let (id, exists) = match draft {
                Draft::Cable(id, _) => (&*id, profiles.cables.contains_key(id)),
                Draft::Slide(id, _) => (&*id, profiles.slides.contains_key(id)),
            };
            ui.strong(id);
            let validation = ui.scope(id.clone(), |ui| {
                draft.edit(ui, bundle, spec.or(self.repair_spec.as_ref()))
            });
            if let Err(error) = &validation {
                ui.colored_label(ui.p.yellow, error);
            }
            let (apply, delete, cancel) = ui.row(|ui| {
                (
                    ui.enabled_action(validation.is_ok(), "Apply"),
                    exists && ui.destructive("Delete"),
                    ui.button("Cancel"),
                )
            });
            if apply || delete || cancel {
                self.repair_spec = None;
                let draft = self.draft.take().unwrap();
                if !cancel {
                    draft.commit(bundle, delete);
                    return true;
                }
            }
            false
        })
    }

    fn list(&mut self, ui: &mut Form, bundle: &RobotCadBundle) {
        let profiles = &bundle.overrides.components;
        let n = super::mate_connectors(&bundle.constraints.connectors).count();
        if n < 2 {
            ui.weak("Add named mate connectors on the supports and moving stages in Onshape, then reimport.");
        }
        for (id, c) in &profiles.cables {
            let length = c.length_m * 1000.0;
            if ui.button(format!(
                "{id} · {} pulleys · {length:.1} mm",
                c.pulleys.len()
            )) {
                self.draft = Some(Draft::Cable(id.clone(), c.clone()));
            }
        }
        for (id, s) in &profiles.slides {
            if ui.button(id) {
                self.draft = Some(Draft::Slide(id.clone(), s.clone()));
            }
        }
    }
    pub(super) fn begin(&mut self, bundle: &RobotCadBundle, points: &[String], guide: bool) {
        let p = &bundle.overrides.components;
        self.draft = Some(if guide {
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
        } else {
            let id = (1..)
                .map(|i| format!("String {i}"))
                .find(|id| !p.cables.contains_key(id))
                .unwrap();
            let mut line = Cable {
                start: points[0].clone(),
                end: points.last().unwrap().clone(),
                ..Default::default()
            };
            for entry in &points[1..points.len() - 1] {
                line.pulleys
                    .push(ozton_robot_model::components::mechanical::cable::Pulley {
                        entry: entry.clone(),
                        ..Default::default()
                    });
            }
            if let Ok(robot) = bundle.compile() {
                if let Ok(length) = line.initial_path_m(&robot) {
                    line.length_m = length;
                }
            }
            Draft::Cable(id, line)
        });
    }
}

impl Draft {
    fn edit(
        &mut self,
        ui: &mut Form,
        bundle: &RobotCadBundle,
        spec: Option<&SimRobotSpec>,
    ) -> Result<(), crate::HubError> {
        let spec = spec.ok_or("Resolve the other robot model errors before editing routes.")?;
        let cad = &bundle.constraints;
        match self {
            Self::Cable(_, line) => {
                controls::route(ui, cad, line);
                let path = line.initial_path_m(spec)?;
                ui.row(|ui| {
                    ui.monospace(format!("Path {:.2} mm", path * 1000.0));
                    if ui.button("Fit to path") {
                        line.length_m = path;
                    }
                });
                controls::millimeters(ui, "Unstretched length", &mut line.length_m);
                line.validate(spec)?;
                let slack = (line.length_m - path) * 1000.0;
                let label = if slack >= 0.0 { "slack" } else { "stretch" };
                ui.weak(format!("{:.2} mm {label} at the CAD pose", slack.abs()));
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
