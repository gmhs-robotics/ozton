use super::*;
impl Draft {
    pub(super) fn edit(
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

    pub(super) fn commit(self, bundle: &mut RobotCadBundle, delete: bool) {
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
