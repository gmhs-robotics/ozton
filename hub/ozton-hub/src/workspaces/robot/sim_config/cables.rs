//! Edit an ordered route without committing partially selected connectors.
use ozton_robot_model::{
    components::mechanical::cable::{Cable, LinearSlide},
    CadConnector, RobotCadBundle, SimRobotSpec,
};

use crate::Form;

mod controls;
mod draft;
#[cfg(test)]
mod tests;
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
            let draft = self.draft.as_ref().unwrap();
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

    fn list(&mut self, ui: &mut Form, bundle: &RobotCadBundle) {
        let profiles = &bundle.overrides.components;
        let n = super::mate_connectors(&bundle.constraints.connectors).count();
        if n < 2 {
            ui.weak("Add named mate connectors on the supports and moving stages in Onshape, then reimport.");
        }
        for (id, c) in &profiles.cables {
            let length = c.length_m * 1000.0;
            if ui.button(format!("{id} · {length:.1} mm")) {
                self.open(id, c);
            }
        }
        for (id, s) in &profiles.slides {
            if ui.button(id) {
                self.draft = Some(Draft::Slide(id.clone(), s.clone()));
            }
        }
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
